#!/bin/sh
# Host-test coverage (clang source-based coverage) of the same sources and
# flags as test/Makefile, into cfg/coverage/. Flight-image configuration
# (-DAHOVER_FLIGHT_BUILD=1) for the flight task and link.
set -e
APP=$(cd "$(dirname "$0")/../.." && pwd)
T=$APP/test; OUT=$APP/cfg/coverage; B=$OUT/build
rm -rf "$OUT"; mkdir -p "$B"
cd "$T"
CORE="../src/inspection/ranger_reallife.c ../src/inspection/margin_estimator_reallife.c ../src/inspection/channel_governor_reallife.c ../src/inspection/actuation_reallife.c ../src/inspection/monitors_reallife.c ../src/inspection/inspection_drone_reallife.c"
PURE="../src/ahover_safety.c ../src/ahover_trigger.c ../src/ahover_ringlog.c ../src/ahover_proto.c ../src/ahover_rangestats.c ../src/ahover_hal.c ../src/ahover_contracts.c ../src/ahover_start.c"
COV="-fprofile-instr-generate -fcoverage-mapping -O0 -g"
cc -std=gnu11 -Wall $COV -I../src/inspection -I../src -o $B/test_inspection inspection/test_inspection_reallife.c $CORE -lm
cc -std=gnu11 -Wall $COV -I../src -o $B/test_ahover test_ahover.c $PURE $CORE -lm
cc -std=gnu11 -Wall $COV -I../src -o $B/test_hal test_hal.c $PURE $CORE -lm
FL="-std=gnu11 -Wall $COV -include $APP/cfg/scripts/cov_exit.h -Istubs -I../src -DAHOVER_FLIGHT_BUILD=1 -Wno-tautological-constant-compare"
cc $FL -o $B/test_flight test_flight.c ../src/ahover_datalog.c ../src/ahover_watchdog.c $PURE $CORE -lm
cc $FL -DAHOVER_BATTERY_CHECKS=0 -DAHOVER_CFG_FLOW_FROM_M=0.25 -DAHOVER_FLOW_LOW_STEPS=5 -o $B/test_flight_options test_flight.c ../src/ahover_datalog.c ../src/ahover_watchdog.c $PURE $CORE -lm
mkdir -p $B/run   # tests write sample files relative to build/
for t in test_inspection test_ahover test_hal test_flight test_flight_options; do
  ( cd $B/run && mkdir -p build && LLVM_PROFILE_FILE=$B/$t-%p-%m.profraw ../$t > $OUT/$t.log 2>&1; echo "$t exit $?" )
done
# One profile per binary: the variant builds (flight image, options image) compile some
# functions differently, so a merged profile would drop their counts. The union is taken
# in cfg/scripts/build_cfg.py.
for t in test_inspection test_ahover test_hal test_flight test_flight_options; do
  xcrun llvm-profdata merge -o $B/$t.profdata $B/$t-*.profraw
  xcrun llvm-cov export -format=lcov -instr-profile $B/$t.profdata $B/$t > $OUT/$t.lcov
done
xcrun llvm-cov report -instr-profile $B/test_flight.profdata $B/test_flight ../src ../src/inspection > $OUT/summary_test_flight.txt
xcrun llvm-cov show -format=html -show-branches=count -instr-profile $B/test_flight.profdata $B/test_flight -output-dir $OUT/html_test_flight ../src
