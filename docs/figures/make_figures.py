"""Generate README analysis figures from MotorGuard logs.

Usage: python make_figures.py <repo_root> <out_dir>
All numbers come from logs/2026-12-25/*.log and
firmware/ml_comparison_r4.9_r5.0/data/windows.csv; nothing is simulated.
"""
import re, sys, os
import numpy as np, pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm

ROOT, OUT = sys.argv[1], sys.argv[2]
os.makedirs(OUT, exist_ok=True)
LOG = os.path.join(ROOT, "logs", "2026-12-25")

for f in fm.findSystemFonts():
    if "NotoSansCJK-Regular" in f or "NotoSansCJK-Bold" in f:
        fm.fontManager.addfont(f)
plt.rcParams.update({
    "font.family": "Noto Sans CJK JP", "font.sans-serif": ["Noto Sans CJK TC", "Noto Sans CJK JP"],
    "axes.unicode_minus": False, "font.size": 11,
    "axes.edgecolor": "#c8c8c8", "axes.labelcolor": "#191919", "xtick.color": "#666666",
    "ytick.color": "#666666", "axes.grid": True, "grid.color": "#ececec", "grid.linewidth": 0.8,
    "axes.spines.top": False, "axes.spines.right": False, "figure.facecolor": "white",
    "axes.titleweight": "bold", "axes.axisbelow": True, "axes.titlesize": 12, "axes.titlelocation": "left",
})
TXT, TXT2 = "#191919", "#666666"
CX, CY, CZ = "#257de0", "#f47230", "#00b894"      # categorical slots 1-3 (validated default)
GOOD, WARN, SERIOUS, CRIT = "#0aac23", "#fbb315", "#f18a59", "#dc3c3d"
NEUTRAL = "#efefef"

def tsec(line):
    h, m, s = line[:12].split(":")
    return int(h) * 3600 + int(m) * 60 + float(s)

def read(name):
    with open(os.path.join(LOG, name), encoding="utf-8", errors="replace") as f:
        return f.read().splitlines()

def cmd_time(lines, ch, board, last=True):
    hits = [tsec(l) for l in lines if f"送出 '{ch}' 給 Board {board}" in l]
    return hits[-1] if last else hits[0]

RE_B = re.compile(r"B\| REAL_PI_\w+,\d+,state=(\d+),run=\d+,target=([\d.]+),rpm=([\d.]+).*?mA=(-?[\d.]+).*?duty=(\d+)")
RE_OF = re.compile(r"A\| #OF,(\d+),([\d.eE+-]+),([\d.eE+-]+),([\d.eE+-]+)")
RE_LIVE = re.compile(r"A\| A2,LIVE,.*?decision=(\w+),.*?severity=(\d+),.*?rpm=([\d.na]+),.*?proc_us=(\d+)")
RE_HY = re.compile(r"A\| #HY50,(\d+),([\d.na]+),(\d+),(\d+),(\d+),(\d+),(\d+),(\d+),(\d+)")

def b_series(lines, t0, t1):
    rows = []
    for l in lines:
        m = RE_B.search(l)
        if m and t0 - 0.5 <= tsec(l) <= t1:
            st, tg, rpm, ma, duty = m.groups()
            rows.append((tsec(l) - t0, int(st), float(tg), float(rpm), float(ma), int(duty)))
    return pd.DataFrame(rows, columns=["t", "state", "target", "rpm", "mA", "duty"])

def of_series(lines, t0, t1):
    rows = []
    for l in lines:
        m = RE_OF.search(l)
        if m and t0 <= tsec(l) <= t1:
            rows.append((tsec(l), int(m[1]), float(m[2]), float(m[3]), float(m[4])))
    return pd.DataFrame(rows, columns=["ts", "win", "x", "y", "z"])

def live_series(lines, t0, t1):
    rows = []
    for l in lines:
        m = RE_LIVE.search(l)
        if m and t0 <= tsec(l) <= t1:
            rows.append((tsec(l), m[1], int(m[2]), m[3], int(m[4])))
    return pd.DataFrame(rows, columns=["ts", "decision", "sev", "rpm", "proc_us"])

def first_change(df, cond):
    s = df[cond(df)]
    return float(s.t.iloc[0]) if len(s) else None

def note(fig, s):
    fig.text(0.01, 0.005, s, fontsize=8.5, color=TXT2, ha="left", va="bottom")

def save(fig, name):
    fig.savefig(os.path.join(OUT, name), dpi=150)
    plt.close(fig)
    print("wrote", name)

# ---------------------------------------------------------------- 01 PI control
L = read("MVP_H6b_LIVE_20261225.log")
t0 = cmd_time(L, "s", "B")
b = b_series(L, t0, t0 + 30)
run = b[b.duty > 0]
t_end = float(run.t.iloc[-1]) + 0.3
b = b[b.t <= t_end + 2]
fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 6), sharex=True, gridspec_kw={"height_ratios": [2.2, 1]})
a1.plot(b.t, b.rpm, color=CX, lw=2, label="實測轉速")
a1.plot(b.t, b.target, color=TXT2, lw=1.5, ls="--", label="目標轉速 279.7 rpm")
steady = run[run.t >= 5]
err = steady.rpm.mean() - 279.7
a1.set_ylabel("轉速（rpm）"); a1.set_ylim(0, 320)
a1.legend(loc="center right", frameon=False)
a1.set_title("PI 轉速控制：正常運轉一次完整試運轉（H6b LIVE）")
a1.text(0.01, 0.06, f"啟動 5 s 後平均轉速 {steady.rpm.mean():.1f} rpm（目標 279.7，差 {err:+.1f} rpm）；PWM 幾乎一直在上限 600‰",
        transform=a1.transAxes, fontsize=9.5, color=TXT)
a2.step(b.t, b.duty, where="post", color=CY, lw=2)
a2.set_ylabel("PWM（‰）"); a2.set_ylim(0, 700); a2.set_xlabel("自馬達啟動起（秒）")
a2.text(t_end, 640, "24 s 試運轉時間到，自動停機", fontsize=9, color=TXT2, ha="right")
fig.tight_layout(rect=(0, 0.03, 1, 1))
note(fig, "資料：logs/2026-12-25/MVP_H6b_LIVE_20261225.log（Board B 遙測）。電源 6.00 V／0.10 A 限流。")
save(fig, "01_pi_speed_control.png")

# ---------------------------------------------------------------- 02 derate test (VIB2)
L = read("MVP_H6b_VIB2_20261225.log")
t0 = cmd_time(L, "s", "B"); tl = cmd_time(L, "l", "A") - t0
b = b_series(L, t0, t0 + 22)
t_der = first_change(b, lambda d: d.duty == 450)
t_flt = first_change(b, lambda d: (d.state == 5) & (d.t > 1))
of = of_series(L, t0 + tl + 0.3, t0 + 21); of["t"] = of.ts - t0
lv = live_series(L, t0 + tl + 0.3, t0 + 21); lv["t"] = lv.ts - t0
fig, axs = plt.subplots(4, 1, figsize=(10, 9), sharex=True, gridspec_kw={"height_ratios": [2, 1, 2, 0.55]})
a1, a2, a3, a4 = axs
a1.plot(b.t, b.rpm, color=CX, lw=2, label="實測轉速")
a1.plot(b.t, b.target, color=TXT2, lw=1.5, ls="--", label="目標轉速")
a1.set_ylabel("轉速（rpm）"); a1.set_ylim(0, 320); a1.legend(loc="lower left", frameon=False, ncol=2)
a1.set_title("減速（降載）測試：手機鬧鐘震動干擾（VIB2）")
a2.step(b.t, b.duty, where="post", color=CY, lw=2); a2.set_ylabel("PWM（‰）"); a2.set_ylim(0, 700)
for c_, lab, d in ((CX, "X", "x"), (CY, "Y", "y"), (CZ, "Z", "z")):
    a3.plot(of.t, of[d], color=c_, lw=2, marker="o", ms=4, label=f"{lab} 軸")
a3.set_ylabel("振動 RMS（m/s²）"); a3.legend(loc="upper right", frameon=False, ncol=3)
a3.set_ylim(0, max(1.2, of.z.max() * 1.1))
smap = {0: (GOOD, "正常"), 1: (WARN, "警告候選"), 2: (SERIOUS, "警告"), 3: (CRIT, "異常")}
for _, r in lv.iterrows():
    col, _lab = smap.get(r.sev, (NEUTRAL, "未判定"))
    a4.barh(0, 0.48, left=r.t - 0.24, height=0.8, color=col, edgecolor="white", linewidth=1)
a4.set_yticks([]); a4.set_ylim(-0.6, 0.6); a4.grid(False)
a4.set_ylabel("診斷", rotation=0, ha="right", va="center")
from matplotlib.patches import Patch
used = sorted(set(int(s) for s in lv.sev))
a4.legend(handles=[Patch(color=smap.get(s, (NEUTRAL, ""))[0], label=smap[s][1] if s in smap else "未判定（轉速變動中或已停機）") for s in used],
          loc="upper center", bbox_to_anchor=(0.5, -0.9), ncol=len(used), frameon=False, fontsize=9.5)
for ax in axs:
    for x_, lab in ((tl, "切換即時感測"), (t_der, "降載"), (t_flt, "保護停機")):
        if x_ is not None:
            ax.axvline(x_, color="#9a9a9a", lw=1, ls=":")
            if ax is a1:
                yy = {"切換即時感測": 150, "降載": 300, "保護停機": 300}[lab]
                ax.text(x_ - 0.15 if lab == "切換即時感測" else x_ + 0.15, yy, f"{lab}\n{x_:.1f} s", fontsize=9, color=TXT,
                        ha="right" if lab == "切換即時感測" else "left", va="top")
a4.set_xlabel("自馬達啟動起（秒）"); a4.set_xlim(0, 21)
fig.tight_layout(rect=(0, 0.065, 1, 1))
note(fig, "資料：logs/2026-12-25/MVP_H6b_VIB2_20261225.log。切換即時感測前 Board A 用預錄正常資料啟動，沒有實測振動。\n停機後馬達已停，仍量到的振動推測是鬧鐘持續震動。")
save(fig, "02_derate_test.png")

# ---------------------------------------------------------------- windows.csv
W = pd.read_csv(os.path.join(ROOT, "firmware", "ml_comparison_r4.9_r5.0", "data", "windows.csv"))
normal280 = W[(W.label == 0) & (W.rpm > 260)]
vib280 = W[(W.label == 1) & (W.split == "vibration_cv")]

# ---------------------------------------------------------------- 03 triaxial sensor test
fig, axs = plt.subplots(1, 3, figsize=(10, 4.6))
rng = np.random.default_rng(0)
for ax, d, c_, lab in zip(axs, ("rms_x", "rms_y", "rms_z"), (CX, CY, CZ), ("X 軸", "Y 軸", "Z 軸")):
    for i, (grp, name) in enumerate(((normal280, f"正常運轉\n（{len(normal280)} 窗）"), (vib280, f"手機震動\n（{len(vib280)} 窗）"))):
        y = grp[d].values; x = i + rng.uniform(-0.18, 0.18, len(y))
        ax.scatter(x, y, s=22, color=c_ if i else "#9a9a9a", alpha=0.75 if i == 0 else 0.95,
                   edgecolor="white", linewidth=0.6, zorder=3)
        ax.hlines(np.median(y), i - 0.3, i + 0.3, color=TXT, lw=2, zorder=4)
    ax.set_xticks([0, 1]); ax.set_xticklabels([f"正常運轉\n（{len(normal280)} 窗）", f"手機震動\n（{len(vib280)} 窗）"])
    ax.set_xlim(-0.6, 1.6); ax.set_title(lab); ax.set_ylim(bottom=0)
axs[0].set_ylabel("振動 RMS（m/s²）")
fig.suptitle("三軸感測器測試：280 rpm 正常運轉 vs 手機震動", x=0.01, ha="left", fontweight="bold", fontsize=13)
fig.tight_layout(rect=(0, 0.04, 1, 0.97))
note(fig, "每點為一個 512 點分析窗，橫線為中位數。正常：6 次正常運轉（含 H6b）；震動：VIB、VIB2 各 4 窗。資料：firmware/ml_comparison_r4.9_r5.0/data/windows.csv")
save(fig, "03_triaxial_sensor_test.png")

# ---------------------------------------------------------------- 04 Board A timing
# Two explicitly defined sets (same as Common Facts v2.1 E15):
#  all  = every A2,LIVE line with proc_us in the three logs (includes idle and post-stop windows)
#  run  = lines between PC START and first Board B FAULT: H6b L6168-7053, VIB L5306-5663, VIB2 L4193-4559
RUN_SEG = {"MVP_H6b_LIVE_20261225.log": (6168, 7053), "MVP_H6b_VIB_20261225.log": (5306, 5663),
           "MVP_H6b_VIB2_20261225.log": (4193, 4559)}
RE_PUS = re.compile(r"A2,LIVE.*proc_us=(\d+)")
p_all, p_run, fs = [], [], []
for name, (a0, a1) in RUN_SEG.items():
    for i, l in enumerate(read(name), 1):
        m = RE_PUS.search(l)
        if m:
            v = int(m[1]) / 1000; p_all.append(v)
            if a0 <= i <= a1: p_run.append(v)
        m = re.search(r"A2,STATUS2,.*?fs=([\d.]+).*?proc_us_max=(\d+)", l)
        if m: fs.append((float(m[1]), int(m[2]) / 1000))
p_all = np.array(p_all); p_run = np.array(p_run)
fsv = np.array([f for f, _ in fs]); pmax = max(p for _, p in fs)
period = 512 / fsv.mean() * 1000
fig, ax = plt.subplots(figsize=(10, 3.4))
rows = [(f"運轉時段（{len(p_run)} 筆）", np.median(p_run), f"中位數 {np.median(p_run):.1f} ms，最大 {p_run.max():.1f} ms"),
        (f"三份 Log 全部（{len(p_all)} 筆）", np.median(p_all), f"中位數 {np.median(p_all):.1f} ms（含靜止與停機後）")]
for i, (lab, med, txt) in enumerate(rows):
    y = 1 - i
    ax.barh(y, period, color=NEUTRAL, height=0.5, edgecolor="#c8c8c8")
    ax.barh(y, med, color=CX, height=0.5)
    ax.text(med + 6, y, txt, va="center", fontsize=10, color=TXT)
ax.set_yticks([1, 0]); ax.set_yticklabels([r[0] for r in rows])
ax.text(period - 6, 1.42, f"每窗可用時間約 {period:.0f} ms（512 點 ÷ {fsv.mean():.1f} Hz）", ha="right", fontsize=10, color=TXT)
ax.set_xlim(0, period * 1.02); ax.set_ylim(-0.5, 1.7); ax.set_xlabel("毫秒（ms）"); ax.grid(axis="y", visible=False)
ax.set_title("Board A 即時性：每窗特徵計算＋診斷的處理時間")
fig.tight_layout(rect=(0, 0.1, 1, 1))
note(fig, f"資料：H6b LIVE、VIB、VIB2 的 A2,LIVE proc_us。運轉時段＝各次 PC 送 START 至 Board B 首見 FAULT。{len(fs)} 筆 STATUS2 的 proc_us_max 最高 {pmax:.1f} ms，\nmpu_ovf 全為 0。只計 r4b_process 執行時間，不含擷取整窗、傳輸與機械反應；觀測最大值不是最壞時間保證。")
save(fig, "04_board_a_timing.png")
