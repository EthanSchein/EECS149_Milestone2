# Prompt: build the control flow graph of the InspectionDrone firmware app

## Role

You are a senior embedded-systems engineer who does static analysis and timing
analysis of safety-relevant flight firmware: hard real-time control on ARM
Cortex-M, FreeRTOS, and verification (WCET, stack bounds, MISRA-style review,
DO-178C-style structural coverage). Treat this as a **certification-grade
artifact**. Every edge in the graph must trace to a line of source or to a
documented RTOS/hardware mechanism. Do not draw an edge you cannot cite.

## The system (read this before opening any code)

- **Target:** Crazyflie 2.1, STM32F405 (Cortex-M4F, `-mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16`),
  FreeRTOS, Bitcraze crazyflie-firmware, Kbuild.
- **Code under analysis:** the out-of-tree app `examples/app_autonomous_hover/`.
  - `src/inspection/`: the **core** (pure C, from the simulation): `insp_step()` → rangers →
    margin estimators → channel governors → contract monitors → mode logic
    (`TAKEOFF GOVERNED RETREAT HOVER DONE LAND REFUSED`).
  - `src/ahover_*.c`: the **platform**. Pure modules (`hal, contracts, safety, start, trigger,
    ringlog, proto, rangestats`) and firmware glue (`main, sensors, flight, link, watchdog,
    datalog, summary, led, actuator_{flight,bench}`).
- **Build variants (they give different graphs):**
  `AHOVER_FLIGHT_BUILD=0` (bench: `ahover_actuator_bench.c`, cannot command motors) vs `=1`
  (flight: `ahover_actuator_flight.c`, commander + supervisor). The `INSP_*` / `AHOVER_LOG_*`
  `-D` defines in `src/Kbuild` and `#if` blocks (e.g. the bench-only `testStall` in
  `flightTaskCycle`) change the paths. **Analyze the FLIGHT image first.** Then diff bench against it.
- **Concurrency model (the source of most CFG errors):**

  | Task | Prio | Stack (words) | Activation | Entry |
  |---|---|---|---|---|
  | AHV-SENS | 2 | 400 | periodic 100 ms, `vTaskDelayUntil` | `ahoverSensorTask` (`ahover_sensors.c`) |
  | AHV-FLT | 2 | 800 | `ulTaskNotifyTake` from SENS (timeout `AHOVER_SAMPLE_WAIT_MS`) | `ahoverFlightTask` → `flightTaskCycle` (`ahover_flight.c`) |
  | AHV-LINK | 1 | 300 | app-channel packets (BLE/USB) | `ahoverLinkTask` (`ahover_link.c`) |
  | firmware stabilizer | high | — | 1 kHz | `stabilizer.c`: Kalman → commander → supervisor → PID → motors |

  Shared data: `snapLock` mutex (snapshot), the datalog mutex, `taskENTER_CRITICAL` sections around
  the START handshake (`ahoverFlightPostStart` / `ahoverFlightStartDecision`), and the commander
  setpoint queue. Entry is `appInit()`, which overrides the weak default, so `appMain()` is **dead code**.
- **Spec to check the graph against:** `README.md` §1 (architecture), §5 (state machine table),
  §11–14 (timing bounds, start/land scenarios, fault table). `HARDWARE_VALIDATION.md` lists the staged tests.

## What to build: four layers, each its own deliverable

Build from the bottom up, and keep the layers separate. Do not merge them into one huge graph.

1. **Intraprocedural CFGs (basic-block level)** for every function on a flight path. At minimum:
   `flightTaskCycle`, `stepInit/Idle/Preflight/Flight/Touchdown`, `serviceStartRequest`,
   `insp_step` and everything it calls, `ahoverHalRequestLand`, `ahoverHalFillInput`,
   `ahoverHalConvertOutput`, the envelope monitor and failsafe lander in `ahover_safety.c`, the
   watchdog, and the sensor task body.
   Mark on each graph: loop headers with their **bound** (and its source), early returns, `switch`
   fall-throughs and `default:`, float-comparison branches where NaN goes a different way
   (e.g. `margin <= d_min + eps` is false for NaN), and every call into firmware (`commanderSetSetpoint`,
   `supervisor*`, `paramGet*`, `crtpSendPacket`).
2. **Call graph** (static). Include function pointers and weak-symbol overrides. Separate the **core**
   from the **platform**. Show the README's claim that the core never calls into the firmware as an
   edge set that must be empty, and check it.
3. **State-level graphs (hierarchical, the one people will actually read):**
   - Platform FSM: `INIT → IDLE → PREFLIGHT{COUNTDOWN, EST_RESET, CONVERGE, ARM} → FLIGHT → TOUCHDOWN → DONE → IDLE`, plus `FAULT`.
   - Core mode FSM inside FLIGHT: `TAKEOFF / GOVERNED / RETREAT / HOVER / LAND / DONE / REFUSED`.
   - Label every transition with **guard / source line / timeout bound**. Example:
     `PREFLIGHT→IDLE [up-sensor cover ≥0.2 s] ahover_flight.c:NNN`.
   - Overlay the **asynchronous edges** that are not in any `switch`: BLE LAND / e-stop (LINK → FLT
     through params and the start handshake), the supervisor's tumble and 2 s setpoint-timeout
     cut-off, the failsafe lander in SENS when FLT stalls > 0.35 s, `assertFail()` → reboot.
4. **Inter-task / timing graph:** SENS ⟶notify⟶ FLT ⟶setpoint⟶ commander ⟶ stabilizer, and LINK
   against the shared locks. Annotate periods, priorities, lock hold times, and the GL1 and GL2
   latency bounds (50 ms / 150 ms). This is the input to WCET and response-time analysis.

## Key tools: use each where it is strongest

Use the compiler's own view of the code, not a regex over the source. Cross-check every layer against a second tool.

| Purpose | Tool | How to use it here |
|---|---|---|
| Exact compile flags | `bear` or `compiledb` → `compile_commands.json` | Run `bear -- make AHOVER_FLIGHT=1`. Every later tool must use these flags and `-D`s, or the `#if` branches will be wrong |
| CFG as the compiler sees it (pre-optimization) | **GCC** `-fdump-tree-cfg-graph`, `-fdump-tree-optimized-graph` (arm-none-eabi-gcc, same version as the build) | Add to `EXTRA_CFLAGS` for the app objects. Produces `.dot` per function |
| Clang CFG / call graph | `clang -cc1 -analyze -analyzer-checker=debug.ViewCFG,debug.ViewCallGraph` or `debug.DumpCFG` | Gives a second opinion on source-level CFGs. Also run `scan-build` for infeasible/dead paths |
| CFG of what actually flies (post-optimization) | **Ghidra** (headless, `analyzeHeadless` + a script to export functions and blocks) or `arm-none-eabi-objdump -d` on `build/cf2.elf`, with `build/cf2.map` | Inlining and tail calls change the real graph. WCET must be computed on this one |
| Stack depth per path | GCC `-fstack-usage` + `-fcallgraph-info=su` (GCC ≥ 10) or `puncover` / `checkstack.pl` | Check against 800 / 400 / 300 words. Flag any recursion or VLA |
| Static call graph / cross-check | `cflow`, `doxygen` + `HAVE_DOT=YES CALL_GRAPH=YES`, or **CodeQL** (`cpp` DB from the same build) | CodeQL queries: "core functions reaching firmware symbols", "paths to `commanderSetSetpoint` not passing the envelope check" |
| Formal path properties | **Frama-C** (EVA for value ranges and NaN; WP for the FSM invariants) | Prove, for example: no path from IDLE arms the motors without `gateOk`; `insp_step` output is always finite |
| WCET | **aiT / OTAWA / Bound-T** on the ELF (static), plus measurement via DWT `CYCCNT` and `insp.stepUsMax` | Compare static bounds with the measured max from the flight logs |
| Schedulability | Hand response-time analysis, or **MAST** / **Cheddar** | Inputs from layer 4 |
| Drawing | **Graphviz** (`dot`, `ccomps`, `unflatten`), **yEd** for hierarchical layout | One `.dot` per layer. Generate them; do not draw by hand |
| Coverage check of the CFG | `gcov` / `llvm-cov` on the host tests (`make -C test`: `test_ahover`, `test_hal`, `test_flight`, `test/inspection`) | Overlay executed edges on the CFG. Unexecuted edges are either a missing test or dead code: say which |

(On this machine `arm-none-eabi-gcc` is not on PATH. Use the toolchain from the repo's
`pixi`/`flake.nix` environment that built `build/cf2.elf`, so that the binary and the analysis match.)

## Method

1. Reproduce the flight build, check the `.bin` hash, and generate `compile_commands.json`.
2. Generate the layer 1 and 2 graphs automatically (GCC + Clang). Diff them; differences point to
   macros or `#if` branches to look at.
3. Derive layer 3 by hand **from** the layer 1 graphs, citing lines. Then diff it against the README §5
   table and §13–14. Every row of those tables must map to a path, and every path to a row.
   Report mismatches in both directions.
4. Lift to the ELF (Ghidra/objdump) for the functions that WCET and stack analysis need.
5. Build layer 4. Compute response times and end-to-end latency, and compare with the GL1/GL2 contract bounds and §12.
6. Overlay test coverage, and list the uncovered edges.

## Pitfalls to look for

- Edges hidden by RTOS calls: the notify **timeout** path (the cycle runs on a stale snapshot), mutex
  `portMAX_DELAY` (an unbounded wait: is it really bounded by the other task's hold time?), and
  priority inversion between LINK (1) and FLT (2) on the datalog lock.
- `DEBUG_PRINT` / `crtpSendPacket` must be non-blocking on every path in FLT.
- `uint32_t` millisecond wrap-around in `since()`, and in timeouts that guard transitions.
- NaN/Inf from sensors flowing through float guards. Check where they fall through.
- Bench vs flight `#if` divergence: the safety argument must hold for the **flight** image.
- Paths where a state change and a START reply happen in the same cycle (`serviceStartRequest` is
  called before the `switch`).

## Deliverables

1. `cfg/` with the generated `.dot`/`.svg` per layer, and the script that regenerates them from a clean build.
2. A transition table (CSV): `from, to, guard, action, source_file:line, timing_bound, covered_by_test`.
3. A findings report: spec↔code mismatches, unreachable or dead code (e.g. `appMain`), unbounded
   loops/waits, stack margins, WCET versus the 100 ms period, and the edges no test covers. Rank by
   safety impact.
4. A one-page overview diagram (layer 3 + async overlay) for non-specialists.

Say what you could not determine statically, and what measurement would settle it.
