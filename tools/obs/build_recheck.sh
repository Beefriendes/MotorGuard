#!/bin/bash
# usage: build_recheck.sh <sketch_src_dir> [out]   builds obs_recheck from the board's own C sources
set -e; S=$1; OUT=${2:-obs_recheck}; W=$(mktemp -d); D=$(cd $(dirname $0) && pwd)
for c in $S/*.c; do gcc -O1 -std=c11 -I$S -c $c -o $W/$(basename $c).o; done
g++ -O1 -std=gnu++17 -I$S -c $D/obs_recheck.cpp -o $W/r.o
g++ -o $OUT $W/*.o -lm; rm -rf $W
