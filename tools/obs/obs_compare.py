#!/usr/bin/env python3
"""Compare the board's #OF/#OG/#OP lines with obs_recheck output (offline recomputation from the logged raw window).
usage: python obs_compare.py <board_log> <recheck_output.txt>"""
import re, sys
sys.path.insert(0, __import__("os").path.dirname(__file__))
from obs_decode import lines
def norm(s):
    p = s.split(",")
    if p[0] == "#OG": p = p[:18]          # drop proc_us (board only)
    return ",".join(p)
board = {}
for s in lines(sys.argv[1]):
    if s.startswith(("#OF,", "#OG,", "#OP,")): board.setdefault(s.split(",")[1], []).append(norm(s))
re_ = {}
for s in open(sys.argv[2]):
    s = s.strip()
    if s: re_.setdefault(s.split(",")[1], []).append(norm(s))
same = diff = 0; tdiff = 0
for w, r in re_.items():
    b = board.get(w, [])
    if b == r: same += 1
    else:
        # temporal-only difference (decision/streak/severity/score/label/flags) after a gap in the logged windows
        bb = [x for x in b if not x.startswith("#OG")]; rr = [x for x in r if not x.startswith("#OG")]
        bg = [x.split(",")[:11] for x in b if x.startswith("#OG")]; rg = [x.split(",")[:11] for x in r if x.startswith("#OG")]
        if bb == rr and bg == rg: tdiff += 1
        else:
            diff += 1
            if diff <= 3: print("DIFF window", w, "\n board:", b[:2], "\n recheck:", r[:2])
print(f"windows identical (features, gate, diagnosis, per-profile directions, temporal): {same}")
print(f"windows identical except temporal fields: {tdiff}")
print(f"windows different: {diff}")
sys.exit(1 if diff else 0)
