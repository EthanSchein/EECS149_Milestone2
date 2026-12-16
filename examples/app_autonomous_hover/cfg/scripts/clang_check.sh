#!/bin/sh
# Second opinion from Clang (host, flight-image defines, firmware stubs from test/stubs):
#   - per-TU call graph (debug.DumpCallGraph), compared with GCC's in build_cfg.py
#   - the static analyzer's default checkers (core, deadcode, unix, security) -> cfg/clang/analyzer.txt
set -e
APP=$(cd "$(dirname "$0")/../.." && pwd)
OUT=$APP/cfg/clang; rm -rf "$OUT"; mkdir -p "$OUT"
cd "$APP/test"
FLAGS="-std=gnu11 -Istubs -I../src -I../src/inspection -DAHOVER_FLIGHT_BUILD=1 -DAHOVER_CFG_CRUISE_MPS=0.2 -DAHOVER_CFG_END_X_M=1.5 -DAHOVER_CFG_MISSION_S=25 -DAHOVER_CFG_WALL_M=0.5 -DAHOVER_CFG_FLOW_FROM_M=0.25 -DAHOVER_FLOW_LOW_STEPS=5"
for f in ../src/inspection/*.c ../src/ahover_hal.c ../src/ahover_contracts.c ../src/ahover_safety.c ../src/ahover_start.c \
         ../src/ahover_trigger.c ../src/ahover_ringlog.c ../src/ahover_proto.c ../src/ahover_rangestats.c \
         ../src/ahover_flight.c ../src/ahover_link.c ../src/ahover_watchdog.c ../src/ahover_datalog.c; do
  b=$(basename "$f" .c)
  clang $FLAGS --analyze -Xclang -analyzer-checker=debug.DumpCallGraph -o /dev/null "$f" > "$OUT/$b.callgraph" 2>&1 || echo "callgraph failed: $f"
  clang $FLAGS --analyze -Xclang -analyzer-output=text -Xclang -analyzer-checker=core,deadcode,unix,security.FloatLoopCounter,security.insecureAPI.UncheckedReturn -o /dev/null "$f" >> "$OUT/analyzer.txt" 2>&1 || true
done
grep -c 'warning:' "$OUT/analyzer.txt" || true
