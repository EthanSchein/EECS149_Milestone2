# Control flow graph of the InspectionDrone app: findings

Analysed: the **flight image** as flown, `cf2_insp_flight.bin`
(SHA-256 `4a1979bd…a46a0`, identical to `build/cf2.bin`), built with arm-none-eabi-gcc 14.2.1, `-Os`, and
`-DAHOVER_FLIGHT_BUILD=1 -DAHOVER_CFG_CRUISE_MPS=0.2 -DAHOVER_CFG_END_X_M=1.5 -DAHOVER_CFG_MISSION_S=25
-DAHOVER_CFG_WALL_M=0.5 -DAHOVER_CFG_FLOW_FROM_M=0.25 -DAHOVER_FLOW_LOW_STEPS=5` (battery checks **on**).

**Why the graphs describe what flies.** Every app object was compiled again from its own Kbuild
command line (`src/.*.o.cmd`), in the same Docker image (`cf-arm-build`), with the dump flags
added. For all 24 objects, the disassembly of the recompiled code is identical to the object
linked into `cf2.elf`.

## What is where

| Layer | Files | Made by |
|---|---|---|
| 1. Per-function CFGs | `layer1/<function>.dot` (30 flight-path functions, annotated), `layer1/functions.csv` (all 261: blocks, edges, cyclomatic complexity, loops, firmware calls, size after optimisation) | GCC `-fdump-tree-cfg-graph-lineno` |
| 2. Call graph | `layer2/callgraph.dot`, `core_boundary.txt`, `indirect_calls.txt`, `gcc_vs_clang.txt` | GCC `-fcallgraph-info=su`, `arm-none-eabi-nm`, Clang `debug.DumpCallGraph` |
| 3. State machines | `layer3/platform_fsm.dot`, `layer3/core_fsm.dot`, `layer3/transitions.csv` (63 transitions) | `transitions_spec.py` (written by hand, each entry anchored to source text) + clang coverage |
| 4. Tasks, timing, stack | `layer4/tasks.dot`, `stack.csv`, `stack_crosscheck.txt`, `timing_measured.txt` | `cf2.elf` disassembly, `.su`, the onboard flight logs |
| Overview | `overview.svg` (one page, for non-specialists) | drawn by hand from `transitions.csv` |
| Raw | `gcc/` (dumps, `cf2.elf.dis`), `clang/` (analyzer, call graphs), `coverage/` (lcov, HTML) | scripts below |

Regenerate everything from a clean build (from the firmware root, then the app directory):

```sh
sh examples/app_autonomous_hover/cfg/scripts/gcc_artifacts.sh      # needs Docker image cf-arm-build
sh examples/app_autonomous_hover/cfg/scripts/coverage.sh           # host tests, clang coverage
sh examples/app_autonomous_hover/cfg/scripts/clang_check.sh        # analyzer + Clang call graph
python3 examples/app_autonomous_hover/cfg/scripts/build_cfg.py     # layers 1-4; .svg if Graphviz is installed
```

The transition table cannot go stale without failing loudly. Each transition names the
source text that *is* the transition (`enterState`, `set_mode`, `abortPreflight`, …), and the script
looks it up again on every run. If a transition moves, the cited line moves with it. If it is
deleted, the build fails.

## Findings, ranked by safety impact

### F1 (medium, confirmed by reading; no test): a client can arm and fly the drone during PREFLIGHT

- **Where:** `ahoverActuatorHoldDisarmed()` reverts external arming only in INIT, IDLE, DONE and
  FAULT (`ahover_flight.c:649, 735, 1321, 1339`). The checks that run in every PREFLIGHT phase
  (`ahover_flight.c:793-824`) do not look at `sys->armed` or `sys->externalSetpoint`. Those two are
  first evaluated in the final checks, at the end of PF_CONVERGE (`ahover_safety.c:241, 257`).
- **How it happens:** the firmware has two other arming paths: `crtpSupervisorCB`
  (`src/modules/src/crtp_supervisor.c:161`), `platformSrvTask` (`platformservice.c:148`), the only other callers of `supervisorRequestArming(true)` in the ELF.
  In the flight image they are reachable over BLE and USB.
- **Failure scenario:** START is accepted. During the 5 s countdown, while the operator steps back, a
  client such as cfclient or a phone app sends an arm request and then setpoints. The supervisor is
  armed, and the app sends no setpoint of its own before FLIGHT, so the client's setpoints fly the
  drone. The app reacts only at the final check (5.3–17 s later): `ahoverActuatorArm()` sees
  `supervisorCanArm()` false and aborts with T20 (`ahover_flight.c:903`).
- **Spec:** README §5 says IDLE reverts external arming and §13 blocks a start while a client streams
  setpoints. PREFLIGHT has neither protection.
- **Fix:** add to the PREFLIGHT common checks:
  - in every phase: abort if `sys->externalSetpoint`;
  - before PF_ARM: abort if `sys->armed`, or call `ahoverActuatorHoldDisarmed()`.

  Then add a `test_flight` case that arms externally during the countdown.

### F2 (medium–low, plausible; needs measurement): DEBUG_PRINT can block both app tasks, with priority inversion

- **Where:** every `DEBUG_PRINT` ends in `consolePutchar`, which takes `synch` with
  `portMAX_DELAY` (`src/modules/src/console.c:457`). `synch` is a **binary semaphore**
  (`vSemaphoreCreateBinary`, `console.c:172`), so a holder does not inherit the waiter's priority.
- **On the flight path:** the flight task prints mode changes, a 1 s status line, and landing and
  A9 reports (`reportFlight`, `ahover_flight.c:1096-1128`). The sensor task prints when the watchdog
  trips (`ahover_watchdog.c:55`) and when the motors go off (`ahover_watchdog.c:64`).
- **Failure scenario:**
  1. A priority-0 or priority-1 printer (AHV-LINK prints at `ahover_link.c:195`; firmware param,
     mem, log and PM tasks also print) holds `synch` and is preempted by priority-2/3 work (Kalman,
     CRTP, drivers).
  2. FLT, the flight task (priority 2), blocks on `synch` until that work drains.
  3. If this lasts more than 350 ms, the watchdog in SENS (the sensor task) starts the failsafe
     landing. Because SENS also prints on that path, it can block on the same semaphore.
  4. With both app tasks blocked, the supervisor cuts the motors in the air after 2 s without a
     setpoint (README §14, last fault row).
- **Spec:** README §11 says "the flight task never waits for the link". The CRTP queue send is
  non-blocking (`crtp.c:215`, timeout 0), but the console semaphore in front of it is not.
- **Fix options:** make the flight and sensor tasks' prints conditional, or route them through a
  non-blocking ring that the LINK task drains. The alternative is a firmware change of `synch` to a
  mutex with a bounded timeout.
- **What would settle it:** a SystemView/DWT trace of `synch` wait times under BLE traffic with
  `ahover_ble.py monitor` running.

### F3 (medium for assurance): 17 of 63 transitions are run by no host test

`transitions.csv` has a `covered_by_test` column: line or branch counts merged across the five
host test binaries, including the forked e-stop children (see method notes). The gaps:

| Id | Transition | Why it matters |
|---|---|---|
| T28 | TOUCHDOWN → FAULT on tumble/lock (`ahover_flight.c:1201`) | the supervisor response after a landing |
| T30 | TOUCHDOWN → FAULT on timeout (`:1213`) | the bound "TOUCHDOWN ≤ 6 s" in README §12 |
| P6 | 60 s airborne cap (`ahover_hal.c:429`) | the independent backstop in README §12. It is reachable: with `insp.missionS` near 50 s and a slow takeoff, the mission timer ends after 60 s |
| P4 | controller switched in flight (`ahover_hal.c:418`) | estimator switch (P3) is tested, controller is not |
| C8 | RETREAT → HOVER, reading lost while retreating (`inspection_drone_reallife.c:214`) | the core's own tests cover GOVERNED → HOVER and DONE → HOVER only |
| T19, T20, T24 | final check fails, arm refused, arm timeout (`ahover_flight.c:890, 903, 916`) | preflight aborts on the ground; T19 is the main safety gate before arming |
| T12, T14 | USB plugged in during PREFLIGHT, 25 s PREFLIGHT timeout (`:814, :822`) | on the ground |
| T1-T7 | INIT faults: deck, estimator, controller, API, calibration timeouts | on the ground, before any start. Low risk |

### F4 (low): the watchdog guards FLIGHT only

`ahover_watchdog.c:45` arms the failsafe only in FLIGHT. If the flight task stalls in TOUCHDOWN on a
normal landing, the null setpoints stop. The motors are already off, so this is safe. But the
supervisor still counts the drone as flying for 2 s, and the README (comment at
`ahover_flight.c:1193-1195`) says a setpoint older than 2 s then locks the supervisor until reboot.
This costs availability, not safety.

### F5 (low, plausible): two setpoint writers at the same priority during the watchdog handover

The flight task checks `ahoverWatchdogTripped()` only at the top of `stepFlight`
(`ahover_flight.c:1133`). Suppose the flight task passes that line and is then starved for more than
350 ms by higher-priority work before it sends its setpoint (`:1180`). The watchdog in SENS (also
priority 2, time-sliced) trips and sends the failsafe descent. The flight task then resumes and
overwrites it with its stale velocity command. That holds for at most one sample (100 ms): the next
sample's failsafe setpoint replaces it, and on the next cycle the flight task goes to TOUCHDOWN.
The window and the effect are both bounded. A re-check of `ahoverWatchdogTripped()` just before
`ahoverActuatorSetVelocity` would close it.

### F6 (low): NaN battery voltage is not caught by A6

`inspection_drone_reallife.c:176` tests `in->vbat < p->v_min`, which is false for NaN. The envelope's
battery check uses the power manager's `batteryLow` flag, not the voltage (`ahover_safety.c:397`).
The voltage comes from the ADC and is finite in practice.

Everything else that judges floats was checked and handles NaN:
- the envelope monitor uses `!(x <= limit)` forms, so NaN trips them (`ahover_safety.c:389-427`);
- the estimate is checked with `isfinite` (`ahover_sensors.c:235`);
- the core's output is checked with `isfinite` before it is sent (`ahover_hal.c:228` → P13);
- range readings are integers in mm, so they are never NaN, and the ranger's `<`/`>=` tests reject
  NaN anyway (`ranger_reallife.c:16`).

### F7 (documentation): the README's lock statement is narrower than the code

README §11: "the one lock they share with it is held for a single 72-byte copy". The link task
actually shares **two** locks with the flight task:
- the datalog mutex (one 72-B record, `ahover_datalog.c:108-113`);
- `snapLock`: the STATUS reply copies the snapshot (`handlePacket → buildStatus →
  ahoverSensorsGetSnapshot`), and SENS holds `snapLock` across `ahoverRangeStatsUpdate`
  (`ahover_sensors.c:289-292`).

Both are mutexes with priority inheritance, and every critical section is a bounded copy or a pure
update with no blocking call inside, so the waits are bounded. Only the sentence needs correcting.

## Checks that passed (with the evidence)

| Claim | Result | Evidence |
|---|---|---|
| The core never calls the firmware (README §1) | **holds** | 0 core → non-core edges except `cosf`/`memcpy`; the same on the linked objects (`nm -u src/inspection/*.o`). `layer2/core_boundary.txt` |
| GCC and Clang see the same calls | **yes** | 0 unexplained differences, checked against Clang's transitive graph because `-Os` inlining hoists calls. 29 differences come from host stubs that define FreeRTOS macros differently; 5 are calls inlined at one site. `layer2/gcc_vs_clang.txt` |
| Static analyzer | **0 warnings** | Clang core, deadcode, unix and security checkers over the core, the pure modules and the flight glue. `clang/analyzer.txt` |
| Indirect calls | **1 in the app, resolved** | `ext->clockMs()` at `ahover_hal.c:442` is always `nowMs`. The firmware's indirect calls on the app's paths (printf putc, KVE EEPROM callbacks, motor `setCompare`) are resolved from source |
| Recursion, VLAs, dynamic stack | **none in the app** | The only recursion is in the firmware: an assert inside the `assertFail` handler (a double fault) |
| Loop bounds | **all bounded** | Task loops are bounded by their period or timeout. `handleStart` runs at most 65 × 10 ms. Every other loop is over a constant (≤ 14). `layer1/functions.csv` |
| Bench/flight divergence | **flight is the stricter variant** | The only `#if` paths are: USB check enforced (`ahover_flight.c:98`); horizontal clearance always enforced (`:107`); the bench-only `testStall` (`:1376`) and its params (`ahover_main.c:103`). Each `actuator_*.c` `#error`s in the other image |
| A START in the same cycle as a state change | **safe** | Outside IDLE the request is answered (refused) before the `switch` (`ahover_flight.c:1308-1311`). DONE → IDLE happens inside the switch with a new token, so no START can be accepted in the cycle that enters IDLE |
| LAND request lost between read and clear (`ahover_flight.c:1149/1154`) | **not possible** | The writers (AHV-LINK, the param task) run at priority 1 and cannot preempt the flight task (priority 2) between the two lines. Nothing in between blocks |
| `uint32` ms wrap-around | **safe** | `since()` and the session timer use unsigned or signed differences. The core's float clock is relative to takeoff (≤ 74 s); the preview restarts its clock every 600 s (`PREVIEW_RESTART_MS`) |
| Dead code | **not in the image** | `appMain` (overridden `appInit`), the `ahoverProtoDecode*` functions (used by the host tools) and the retired gesture trigger (`ahoverTriggerUpdate/Reset/Lockout`) have no caller and were removed by `--gc-sections` |
| README §12 timing bounds vs the code | **all match** | INIT 30 s; PREFLIGHT 25 s; takeoff 0.8/0.3 + 3 = 5.7 s; landing backstop 8 + 1 + 5 = 14 s; TOUCHDOWN 6 s; failsafe (0.8 + 0.3)/0.15 + 3 = 10.3 s; airborne cap 60 s |
| README §5 state table vs the code | **match, in both directions** | Every exit in the table is a transition in the code, and every transition in the code is in the table |

### Stack (worst path through `cf2.elf`, plus 204 B of FreeRTOS Cortex-M4F context with lazy FPU state)

| Task | Budget | Worst, normal operation | Margin | If an assert fires at the deepest point |
|---|---|---|---|---|
| AHV-FLT | 3200 B | 1548 B | 51.6 % | 1852 B (42.1 %) |
| AHV-SENS | 1600 B | 804 B | 49.8 % | 1108 B (30.8 %) |
| AHV-LINK | 1200 B | 676 B | 43.7 % | 980 B (18.3 %) |

The worst path for AHV-FLT is `flightTaskCycle (528 B) → ahoverHalPreviewStep → insp_step → cosf →
__kernel_rem_pio2f (416 B)`. The large `cosf` frame is newlib's reduction for very large angle
arguments. Every one of the 145 app frames read from the ELF prologues equals GCC's `.su` value
(`layer4/stack_crosscheck.txt`).

### Timing measured in flight (`layer4/timing_measured.txt`)

- **Logs:** 30 onboard logs (some flights saved under two names), 4 869 FLIGHT records.
- **Cycle spacing:** every one of the 8 251 cycle-to-cycle intervals is exactly 100 ms. The flight
  task's release never slipped by a tick.
- **Data age at the step:** at most 61 ms for the wall and 5 ms for the floor, against the GL2 bound
  of 150 ms. This is a lower bound on publication → decision, as README §4.2 explains.

## What static analysis could not settle, and the measurement that would

| Open question | Why not static | Measurement |
|---|---|---|
| WCET of one cycle against the 100 ms period | No aiT/OTAWA model of the STM32F405 (flash wait states, ART cache). The path is short (`insp_step` cyclomatic 84, no data-dependent loops) | Stage 1: read `insp.stepUsMax` after a full mission. Better: DWT `CYCCNT` around `flightTaskCycle`, maximum over hours of bench preview |
| Response time of AHV-FLT (GL1 ≤ 50 ms) | It shares priority 2 with Kalman, CRTP, SENS and the system task (time-sliced) under priority 3–5 drivers and the 1 kHz stabilizer. Their WCETs are not modelled here | `insp.latMaxMs` after missions under BLE load. The release jitter above is already 0 ticks |
| F2's blocking time on the console semaphore | Depends on the run-time interleaving | SEGGER SystemView, or a DWT timestamp before and after `xSemaphoreTake(synch)` |
| Stack high-water mark | The static bound is the worst *path*, not the worst one *seen* | `uxTaskGetStackHighWaterMark` for the three tasks in the 1 s status line |

## Method notes

- **Graph levels.** Layer 1 uses GCC's *source-level* CFG (before inlining), so that each block maps to
  source lines. Post-optimisation block counts are in the `opt_blocks` column; "inlined/removed" means
  the function has no copy of its own in the image. Stack and indirect calls are taken from the ELF,
  so they describe the optimised code.
- **Coverage capture.** Coverage uses one profile per test binary. The flight-image and options-image
  builds compile some functions differently, and a merged profile silently drops their counts.
  `test_flight` runs its e-stop and latching scenarios in forked children that leave with `_exit()`.
  The coverage build injects `cfg/scripts/cov_exit.h` so those children write their counts too; the
  tests themselves are unchanged. Without it, T13, T16, T18, T22 and T26 would wrongly show as untested.
- **Line vs branch counts.** For a one-line `if (c) { transition; }` the line count only shows that the
  condition was evaluated, so the transition uses the branch count instead (T3-T6, C3/C4).
- **Rendering.** `build_cfg.py` renders every `.dot` to `.svg` next to it when Graphviz `dot` is on
  `PATH` (rendered here with Graphviz 16.1.2: 34 graphs).
