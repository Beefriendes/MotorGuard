#!/bin/bash
# usage: build.sh <sketch_dir> <ino> <out>   host build: real sketch + MPU FIFO model + Board B mock (harness.cpp)
set -e; SK=$1; INO=$2; OUT=$3; T=${HT:-$(cd $(dirname $0) && pwd)}; W=$(mktemp -d)
for c in $SK/src/*.c; do gcc -O1 -std=c11 -I$SK/src -c $c -o $W/$(basename $c).o; done
for c in $SK/src/*.cpp; do g++ -O1 -std=gnu++17 -DFAKE_TXBUF -I$T/fake -I$SK/src -c $c -o $W/$(basename $c).o; done
g++ -O1 -std=gnu++17 -DFAKE_TXBUF -I$T/fake -I$SK -I$SK/src -include $T/wrap.h -x c++ -c $SK/$INO -o $W/ino.o
g++ -O1 -std=gnu++17 -DFAKE_TXBUF -I$T/fake -I$SK/src -c $T/harness.cpp -o $W/h.o
g++ -O1 -std=gnu++17 -DFAKE_TXBUF -I$T/fake -I$SK/src -c $T/mpu_model.cpp -o $W/m.o
g++ -o $OUT $W/*.o -lm; rm -rf $W
