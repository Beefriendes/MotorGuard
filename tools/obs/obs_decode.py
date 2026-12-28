#!/usr/bin/env python3
"""CR-H6-01 observation log decoder (PC side).

Reads a Board A R4.7-OBS log (raw serial text, or an mg_dual_term.py log whose lines look like
"hh:mm:ss.mmm A| ...") and writes:
  obs_windows.csv     one row per complete observation window: identity, telemetry context, 19 features,
                      gate/diagnosis fields, what was sent to Board B
  obs_profiles.csv    one row per window x evaluated profile: path, rules, Inner/Outer directions per feature
  obs_vibration.csv   raw int16 x,y,z per sample (window, sample_index) -- exact board values
  obs_telemetry.csv   every Board B telemetry record (#OM)
  obs_recheck_in.txt  input for obs_recheck (host C tool that recomputes features + diagnosis from raw)
and prints a completeness report (complete / incomplete / checksum-failed windows, #OLOST counts).
usage: python obs_decode.py <log> [out_dir]
"""
import base64, csv, os, re, struct, sys
from collections import OrderedDict

FEATURES = ("rms_x", "rms_y", "rms_z", "peak_x", "peak_y", "peak_z", "crest_factor_x", "crest_factor_y", "crest_factor_z",
            "kurtosis_x", "kurtosis_y", "kurtosis_z", "f1_high_fraction_x", "f1_high_fraction_y", "f1_high_fraction_z",
            "f2_1x_fraction_x", "f2_1x_fraction_y", "f2_1x_fraction_z", "current_mean_ma")
PREFIX = re.compile(r"^\d\d:\d\d:\d\d\.\d{3} A\| ")


def lines(path):
    with open(path, encoding="utf-8", errors="replace") as f:
        for raw in f:
            s = raw.rstrip("\r\n")
            if PREFIX.match(s):
                s = PREFIX.sub("", s)
            elif re.match(r"^\d\d:\d\d:\d\d\.\d{3} (B|PC)\| ", s):
                continue
            yield s


def decode(path):
    wins = OrderedDict(); tel = []; lost = []; bad = []
    for s in lines(path):
        if not s.startswith("#O"):
            continue
        p = s.split(",")
        tag = p[0]
        if tag == "#OLOST":
            lost.append(s); continue
        if tag == "#OM":
            tel.append(p[1:]); continue
        try:
            win = int(p[1])
        except (IndexError, ValueError):
            bad.append(s); continue
        w = wins.setdefault(win, {"blocks": {}, "profiles": []})
        if tag == "#OW":
            w["W"] = p[2:]
        elif tag == "#OS":
            try:
                w["blocks"][int(p[2])] = base64.b64decode(p[3], validate=True)
            except Exception:
                bad.append(s)
        elif tag == "#OE":
            w["E"] = int(p[2])
        elif tag == "#OC":
            w["C"] = p[2:]
        elif tag == "#OF":
            w["F"] = p[2:]
        elif tag == "#OG":
            w["G"] = p[2:]
        elif tag == "#OP":
            w["profiles"].append(p[2:])
        elif tag == "#OD":
            w["D"] = p[2:]
    good = OrderedDict()
    report = {"complete": 0, "incomplete": [], "checksum_failed": [], "lost_records": lost, "malformed_lines": len(bad)}
    for win, w in wins.items():
        if not all(k in w for k in ("W", "E", "C", "F", "G", "D")) or sorted(w["blocks"]) != list(range(8)) or \
                any(len(b) != 384 for b in w["blocks"].values()) or len(w["F"]) != 19:
            report["incomplete"].append(win); continue
        raw = []
        for b in range(8):
            raw += struct.unpack("<192h", w["blocks"][b])
        if (sum(raw) & 0xFFFFFFFF) != w["E"]:
            report["checksum_failed"].append(win); continue
        w["raw"] = [raw[i:i + 3] for i in range(0, 1536, 3)]
        good[win] = w
        report["complete"] += 1
    return good, tel, report


def main():
    path = sys.argv[1]; out = sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(path)[0] + "_obs"
    os.makedirs(out, exist_ok=True)
    good, tel, rep = decode(path)
    W = ["epoch", "t_start_us", "t_end_us", "fs_mhz", "quality", "temporal_id", "fs_hz"]
    C = ["boot", "run", "n_tel", "n_valid", "rpm_mean", "rpm_min", "rpm_max", "current_mean_ma", "max_gap_ms", "motor_state",
         "tel_valid", "telemetry_seq", "t0_ms", "t1_ms", "now_ms"]
    G = ["eligible", "op_reason", "rpm_spread", "candidate", "reason", "best_path", "best_profile", "matched_mask", "n_evals",
         "decision", "streak", "severity", "score", "label", "flags", "disposition", "proc_us"]
    D = ["pub", "sent_severity", "sent_score", "sent_label", "sent_flags", "sent_telemetry_seq", "peer_boot", "peer_run", "sent_ms"]
    with open(f"{out}/obs_windows.csv", "w", newline="") as f:
        cw = csv.writer(f); cw.writerow(["window_id"] + W + C + list(FEATURES) + G + D)
        for win, w in good.items():
            cw.writerow([win] + w["W"] + w["C"] + w["F"] + w["G"] + w["D"])
    P = ["profile", "path", "outer_rules", "inner_rules", "outer_dev", "inner_dev", "outer_dirs", "inner_dirs", "outer_evidence",
         "inner_evidence", "outer_max_z", "inner_max_z"]
    with open(f"{out}/obs_profiles.csv", "w", newline="") as f:
        cw = csv.writer(f); cw.writerow(["window_id"] + P + [f"outer_{n}" for n in FEATURES] + [f"inner_{n}" for n in FEATURES])
        for win, w in good.items():
            for p in w["profiles"]:
                cw.writerow([win] + p + list(p[6]) + list(p[7]))
    with open(f"{out}/obs_vibration.csv", "w", newline="") as f:
        cw = csv.writer(f); cw.writerow(["window_id", "sample_index", "x_raw", "y_raw", "z_raw"])
        for win, w in good.items():
            for i, (x, y, z) in enumerate(w["raw"]):
                cw.writerow([win, i, x, y, z])
    with open(f"{out}/obs_telemetry.csv", "w", newline="") as f:
        cw = csv.writer(f); cw.writerow(["received_ms", "boot", "run", "seq", "rpm_x10", "current_ma", "supply_mv", "duty_permille",
                                         "state", "valid_flags"])
        cw.writerows(tel)
    with open(f"{out}/obs_recheck_in.txt", "w") as f:   # window header + 512 raw rows, consumed by obs_recheck
        f.write(f"{len(good)}\n")
        for win, w in good.items():
            ww, c = w["W"], w["C"]
            f.write(" ".join([str(win)] + ww + c) + "\n")
            for x, y, z in w["raw"]:
                f.write(f"{x} {y} {z}\n")
    print(f"complete windows: {rep['complete']}")
    print(f"incomplete windows: {len(rep['incomplete'])} {rep['incomplete'][:20]}")
    print(f"checksum failed: {len(rep['checksum_failed'])} {rep['checksum_failed'][:20]}")
    print(f"#OLOST lines: {len(rep['lost_records'])} {rep['lost_records'][-3:]}")
    print(f"malformed observation lines: {rep['malformed_lines']}")
    print(f"telemetry records: {len(tel)}")
    print(f"output: {out}")


if __name__ == "__main__":
    main()
