#!/bin/bash
# Usage: tools/regress.sh path/to/original/BoardA_A2_R48
set -euo pipefail
P=$(cd "$(dirname "$0")/.." && pwd); R=$(realpath "$1")
S="$P/BoardA_A2_R48_TinyML"; H="$P/host_test"; export HT="$H"
W=$(mktemp -d); trap 'rm -rf "$W"' EXIT
D="$P/results/host"; mkdir -p "$D"
bash "$H/build.sh" "$R" BoardA_A2_R48.ino "$W/base"
bash "$H/build.sh" "$S" BoardA_A2_R48_TinyML.ino "$W/shadow"
# Compare the behavior that can affect Board B exactly (same timestamps and events), as well as TX and LIVE lines.
run_case() {
    local name=$1 raw=$2 mode=$3; shift 3
    local t0=3 t1=30; if [ "$mode" = a ] || [ "$name" = replay_normal ]; then t0=999; t1=999; fi
    env "$@" "$W/base" "$H/$raw" "$mode" "$t0" "$t1" 70 "$D/${name}_base_usb.txt" 2> "$D/${name}_base_B.txt"
    env "$@" "$W/shadow" "$H/$raw" "$mode" "$t0" "$t1" 70 "$D/${name}_shadow_usb.txt" 2> "$D/${name}_shadow_B.txt"
    cmp "$D/${name}_base_B.txt" "$D/${name}_shadow_B.txt"
    diff -u <(grep -a '^TX,DIAGNOSIS' "$D/${name}_base_usb.txt" || true) <(grep -a '^TX,DIAGNOSIS' "$D/${name}_shadow_usb.txt" || true)
    # Under intentional USB congestion host capture logs can be lost; only compare ordinary LIVE lines at normal bandwidth.
    if [[ "$name" != usb57600 && "$name" != usb19200 ]]; then
        diff -u <(grep -a '^A2,LIVE' "$D/${name}_base_usb.txt" || true) <(grep -a '^A2,LIVE' "$D/${name}_shadow_usb.txt" || true)
    fi
    echo "$name: BoardB_events + TX identical PASS"
    grep -a '^A2,REPLAY_DONE' "$D/${name}_shadow_usb.txt" | head -2 || true
}
run_case normal600 normal_d600_r7.bin r CMDS=16:l,68:i
run_case anomaly450 normal_d450_r4b.bin r CMDS=16:l,68:i
run_case constant600 normal_d600_r7.bin r CMDS=16:l,68:i RPM_JITTER=0
run_case constant450 normal_d450_r4b.bin r CMDS=16:l,68:i RPM_JITTER=0
run_case usb57600 normal_d600_r7.bin r CMDS=16:l,68:i USB_BAUD=57600
run_case usb19200 normal_d600_r7.bin r CMDS=16:l,68:i USB_BAUD=19200
run_case replay_normal normal_d600_r7.bin r
run_case replay_loose normal_d600_r7.bin a
python3 - "$D" <<'PY'
import sys,pathlib,collections
p=pathlib.Path(sys.argv[1])
for f in sorted(p.glob('*_shadow_usb.txt')):
    a=[l.split(',') for l in f.read_text(errors='replace').splitlines() if l.startswith('#TML,')]
    counts=collections.Counter((r[1],int(r[3])) for r in a)
    print(f.stem,dict(counts), 'last_lost=',a[-1][-1] if a else 'NA')
    if 'replay_normal' in f.name: assert counts[('REPLAY_NORMAL',4)]>=51
    if 'replay_loose' in f.name: assert counts[('REPLAY_LOOSE',1)]==55 and sum(v for (s,d),v in counts.items() if s=='REPLAY_LOOSE')==55
    if any(k in f.name for k in ('normal600','anomaly450','constant600','constant450','usb57600','usb19200')):
        assert not any(s=='LIVE' and d in (0,1) for s,d in counts)
PY
echo "REGRESSION PASS"
