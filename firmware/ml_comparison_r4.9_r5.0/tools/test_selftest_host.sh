#!/bin/bash
set -euo pipefail
P=$(cd "$(dirname "$0")/.." && pwd); S="$P/firmware/BoardA_Comparison_SelfTest"; T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
cat > "$T/Arduino.h" <<'EOF'
#pragma once
#include <stdint.h>
#include <cstdio>
#include <chrono>
struct SerialStub{void begin(unsigned){} template<class... A> void printf(const char* f,A... args){std::printf(f,args...);}};
inline SerialStub Serial;
inline void delay(unsigned){}
inline uint32_t micros(){using namespace std::chrono;return (uint32_t)duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();}
EOF
for c in "$S"/src/*.c; do gcc -O2 -std=c11 -Wall -Wextra -Werror -I"$S/src" -c "$c" -o "$T/$(basename "$c").o"; done
cat > "$T/run.cpp" <<'EOF'
#include "BoardA_Comparison_SelfTest.ino"
int main(){setup();loop();return 0;}
EOF
g++ -std=c++17 -O2 -Wall -Wextra -Werror -I"$T" -I"$S" "$T/run.cpp" "$T"/*.o -lm -o "$T/test"
"$T/test" | tee "$T/out"
grep -q 'match=403,total=403,.*verdict=PASS,NO_MG1' "$T/out"
