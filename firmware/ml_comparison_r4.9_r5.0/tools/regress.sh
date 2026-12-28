#!/bin/bash
# Host: actual Board A sketch under Arduino API shim, Board B mock.
set -euo pipefail
P=$(cd "$(dirname "$0")/.." && pwd)
BASE=$(realpath "$1"); H="$P/host_test"; export HT="$H"
W=$(mktemp -d); trap 'rm -rf "$W"' EXIT
D="$P/results/host"; mkdir -p "$D"
bash "$H/build.sh" "$BASE" BoardA_A2_R48.ino "$W/base"
for v in R49_ML R50_Hybrid; do
 bash "$H/build.sh" "$P/firmware/BoardA_$v" BoardA_$v.ino "$W/$v"
done
run_case() {
  local name=$1 raw=$2 mode=$3; shift 3
  local t0=3 t1=30
  if [ "$mode" = a ] || [ "$name" = replay_normal ]; then t0=999; t1=999; fi
  for v in base R49_ML R50_Hybrid; do
    env "$@" "$W/$v" "$H/$raw" "$mode" "$t0" "$t1" 70 "$D/${name}_${v}_usb.txt" 2> "$D/${name}_${v}_B.txt"
    if [ "$v" = base ]; then continue; fi
    cmp "$D/${name}_base_B.txt" "$D/${name}_${v}_B.txt"
    diff -u <(grep -a '^TX,DIAGNOSIS' "$D/${name}_base_usb.txt" || true) <(grep -a '^TX,DIAGNOSIS' "$D/${name}_${v}_usb.txt" || true)
    if [[ "$name" != usb57600 && "$name" != usb19200 ]]; then
      diff -u <(grep -a '^A2,LIVE' "$D/${name}_base_usb.txt" || true) <(grep -a '^A2,LIVE' "$D/${name}_${v}_usb.txt" || true)
    fi
    echo "$name / $v: Board B events and TX identical PASS"
    grep -a '^A2,REPLAY_DONE' "$D/${name}_${v}_usb.txt" | head -2 || true
  done
}
run_case normal600 normal_d600_r7.bin r CMDS=16:l,68:i
run_case anomaly450 normal_d450_r4b.bin r CMDS=16:l,68:i
run_case constant600 normal_d600_r7.bin r CMDS=16:l,68:i RPM_JITTER=0
run_case constant450 normal_d450_r4b.bin r CMDS=16:l,68:i RPM_JITTER=0
run_case usb57600 normal_d600_r7.bin r CMDS=16:l,68:i USB_BAUD=57600
run_case usb19200 normal_d600_r7.bin r CMDS=16:l,68:i USB_BAUD=19200
run_case vib280 vib2_high_four_windows.bin r CMDS=16:l,68:i
run_case replay_normal normal_d600_r7.bin r
run_case replay_loose normal_d600_r7.bin a
python3 - "$D" <<'PY'
import sys,pathlib,collections
p=pathlib.Path(sys.argv[1])
for f in sorted(p.glob('*_R49_ML_usb.txt'))+sorted(p.glob('*_R50_Hybrid_usb.txt')):
    a=[l.split(',') for l in f.read_text(errors='replace').splitlines() if l.startswith(('#ML49,','#HY50,'))]
    print(f.stem,'ML shadow rows:',len(a),'severity counts:',dict(collections.Counter(r[5] for r in a)))
    if f.name.startswith('replay_'):
        # Frozen R4.8 boots LIVE; an initial stationary window before the replay command is legal.
        mode=''
        for line in f.read_text(errors='replace').splitlines():
            if line.startswith('A2,MODE,'): mode=line.split(',')[2]
            if line.startswith(('#ML49,','#HY50,')): assert mode=='LIVE' and line.split(',')[5]=='255'
    if f.name.startswith(('normal600','constant600')): assert any(r[5] in ('0','1','2') for r in a)
    if f.name.startswith(('anomaly450','constant450')): assert a
    if f.name.startswith('vib280'): assert any(r[5]=='2' for r in a), a
PY
echo "PASS 18/18 firmware comparisons"
