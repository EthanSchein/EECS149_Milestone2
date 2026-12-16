# InspectionDrone as a hierarchical finite state machine

The flight image is two state machines, one inside the other:

- **Outer machine** (the platform, `src/ahover_flight.c`): INIT, IDLE, PREFLIGHT, FLIGHT, TOUCHDOWN,
  DONE, FAULT.
- **Inner machine** (the core, `src/inspection/inspection_drone_reallife.c`): TAKEOFF, GOVERNED,
  RETREAT, HOVER, DONE, LAND, REFUSED. It is the **refinement of FLIGHT**. It only reacts while the
  outer machine is in FLIGHT.

| File | What it shows |
|---|---|
| `drone_fsm.svg` | both machines, FLIGHT drawn as a box containing the inner machine |
| `outer_fsm.svg` | the outer machine alone, FLIGHT as one state (left to right, for slides) |
| `inner_fsm.svg` | the inner machine alone |
| `edges.csv` | every edge: guard, action, transition ids, untested ids, source lines |

Every edge carries the ids of the transitions it stands for, from `../layer3/transitions.csv`. That
table is re-anchored to the source code on every run, so each id leads to one line of code. Red ids
are transitions no host test runs. A dashed red edge groups several transitions, some of them untested.

Regenerate (after `build_cfg.py`): `python3 cfg/scripts/build_fsm.py`. The script stops with an
error if a transition in the table is neither drawn nor listed as deliberately left out (see the end
of this file). So the diagram cannot silently fall behind the code.

## Model of computation

- **Time-triggered and synchronous.** The machine reacts once every 100 ms. The sensor task
  releases the flight task (`ahoverSensorTask` → `ulTaskNotifyTake` in `ahoverFlightTask`), and each
  release runs one `flightTaskCycle`: read inputs, take transitions, write outputs. Between
  reactions nothing changes state.
- **Extended state machine.** Guards also read variables the diagram does not draw as states:
  timers (`stateSinceMs`, `mode_since`, mission and airborne clocks), step counters
  (`wall_invalid_steps`, `down_steps`, `still_steps`, `flow_low_steps`), latches (`a9_ok`,
  `done_x`, `motors_stopped`) and the start token. The full state is (outer state, PREFLIGHT phase,
  inner mode, these variables).
- **Deterministic.** In every state the guards are tested in a fixed `if / else if` order. The
  first guard that holds wins, so overlapping guards cannot give two possible next states. Where
  guards on the diagram could hold together, the edge label begins with its rank (`1:`, `2:`, `3:`).
- **Receptive.** Each state has an implicit self-loop "no guard holds / keep the state's output".
  This is the standard convention, so it is not drawn.

### Inputs and outputs

| Inputs (sampled once per reaction) | Outputs |
|---|---|
| Kalman estimate (x, y, z, velocities, variances, reset count) | velocity setpoint to the commander (vx, vy, vz, yaw rate) |
| Multi-ranger: front (wall) and up; Flow deck: down (floor) and flow quality | `motors_off` (inner → outer) |
| Supervisor flags: canArm, canFly, isFlying, tumbled, locked, crashed | arm / disarm requests to the supervisor |
| Battery voltage, USB power, deck presence, estimator and controller type | log record, telemetry, verdict |
| START (token, nonce, age) and LAND from the link task | reason code on every abort |
| Watchdog tripped (from the sensor task) | |

## How the two levels fit together

| Transition | Kind | What it means here |
|---|---|---|
| PREFLIGHT → FLIGHT (T23) | **reset** entry | `insp_init` runs, so the inner machine always starts in TAKEOFF with cleared counters. There is no history: a mission never resumes. |
| FLIGHT → TOUCHDOWN on the watchdog (T25) | **preemptive** exit | tested *before* the inner machine reacts, whatever its mode |
| FLIGHT → FAULT (T26) | **preemptive** exit | tested *before* the inner machine reacts, whatever its mode |
| FLIGHT → TOUCHDOWN on `motors_off` (T27) | **non-preemptive** exit | tested *after* the inner machine reacts, on its output. Only LAND and REFUSED raise `motors_off`, and only once the drone is down |

Inside FLIGHT, one reaction (`ahoverHalFlightCycle`) runs in this order:

1. **Platform checks before the step** (P1–P6): envelope monitor, estimator or controller switched,
   operator LAND, takeoff too long, 60 s airborne cap. If one fires, the mode becomes LAND before the
   core runs, so this cycle's output is already the descent.
2. **The core's step** (`insp_step`): first A6 (C1: battery or flow quality), then the guards of the
   current mode (C2–C12), then the output for the mode it ends in.
3. **Platform checks after the step** (`ahoverHalAfterStep`), ranked: G5 governor (P7) > clearance
   (P8) > accuracy G1c/G2c (P9) > latency GL1/GL2 (P10) > DONE held 2 s (P11) > mission time (P12).
   Then the output must be finite (P13). A request here changes the mode to LAND; the descent starts
   on the next reaction, and P7, P9, P10 and P13 hold zero velocity for this one.

So one reaction can take at most two inner transitions: the core's own, then a platform LAND. The
second always goes into LAND, which the core cannot leave. LAND and REFUSED have no outgoing inner
edges. `ahoverHalRequestLand` ignores a request when the mode is already LAND or REFUSED.

## Outer machine

Guards are listed in the order the code tests them. The first that holds is taken.

| From | Guard | To | Action | Ids |
|---|---|---|---|---|
| (boot) | power-on, or any ASSERT reboots | INIT | | A5 |
| INIT | log/param IDs missing; Flow deck v2 or Multi-ranger missing; estimator ≠ Kalman; controller ≠ PID; not calibrated after 20 s; in INIT > 30 s | FAULT | record the reason | T1–T7 |
| INIT | Kalman converged, or 10 s after calibration | IDLE | new start token | T8 |
| IDLE | START with the current token, a fresh nonce, age ≤ 0.5 s, and every start gate passes | PREFLIGHT (phase COUNTDOWN) | latch parameters, limits and plan; open the log session | T9 |
| PREFLIGHT, every phase | land; up sensor covered ≥ 0.2 s; USB power; tumbled/locked/crashed; in PREFLIGHT > 25 s | IDLE | disarm, new token | T10–T14 |
| PREFLIGHT, by phase | COUNTDOWN 5 s → EST_RESET (request a Kalman reset) → CONVERGE (variance settles, final checks) → ARM (request arming); failures: no reset within 1 s, no convergence within 10 s, a final check fails, arming refused, another Kalman reset, not canFly within 2 s | IDLE on failure | disarm, new token | T15–T22, T24 |
| PREFLIGHT (phase ARM) | supervisor canFly | FLIGHT (inner: TAKEOFF) | freeze parameters, `insp_init` | T23 |
| FLIGHT | 1: watchdog tripped (this task stalled > 0.35 s) | TOUCHDOWN | the sensor task flies the failsafe descent | T25 |
| FLIGHT | 2: tumbled, locked, crashed, or not canFly | FAULT | no further commands (the supervisor already cut the motors) | T26 |
| FLIGHT | 3: `motors_off` from the inner machine (after it reacts) | TOUCHDOWN | null setpoint, verdict | T27 |
| TOUCHDOWN | 1: tumbled, locked or crashed | FAULT | | T28 |
| TOUCHDOWN | 2: supervisor not flying | DONE | disarm, schedule the log freeze | T29 |
| TOUCHDOWN | 3: still flying after 6 s | FAULT | | T30 |
| DONE | log frozen (2 s tail) | IDLE | reset the mission, new start token | T31 |
| FAULT | none | (stays) | latched until reboot | |

PREFLIGHT has four phases inside it (COUNTDOWN, EST_RESET, CONVERGE, ARM). The diagram draws it as
one state, as you specified. The phases are in `../layer3/platform_fsm.svg` and in the
table above.

## Inner machine (refinement of FLIGHT)

"Airborne modes" are TAKEOFF, GOVERNED, RETREAT, HOVER and DONE. Numbers are this image's
parameters (`-DAHOVER_CFG_*` and `ahover_config.h`).

| From | Guard (in test order) | To | Action | Ids |
|---|---|---|---|---|
| (entry) | reset entry from PREFLIGHT | TAKEOFF | `insp_init` | T23 |
| any airborne mode | platform, before the step: envelope trip, operator LAND, estimator or controller switched, airborne 60 s | LAND | | P1–P4, P6 |
| TAKEOFF | platform, before the step: takeoff longer than height / rate + 3 s (5.7 s) | LAND | | P5 |
| any airborne mode | A6: airborne and vbat < 3.2 V, or flow quality low for `q_steps` steps | LAND | `a6_violated` | C1 |
| TAKEOFF | 1: floor reading invalid > 3 steps | LAND | | C2 |
| TAKEOFF | 2: floor ≥ 0.8 m, and A9 (wall ≥ 0.5 m, floor ≥ D_free) holds | GOVERNED | `a9_checked` | C3 |
| TAKEOFF | 2: floor ≥ 0.8 m, and A9 fails | REFUSED | `a9_checked` | C4 |
| GOVERNED | 1: a channel invalid > 3 steps | HOVER | | C5 |
| GOVERNED | 2: wall or floor margin ≤ d_min + ε | RETREAT | | C6 |
| GOVERNED | 3: x ≥ end_x (1.5 m) | DONE | `done_x := x` | C7 |
| RETREAT | 1: a channel invalid > 3 steps | HOVER | | C8 |
| RETREAT | 2: both channels valid and both margins ≥ 0.4 m | GOVERNED | | C9 |
| HOVER | 1: both channels valid | GOVERNED | | C10 |
| HOVER | 2: blind for more than 2 s | LAND | | C11 |
| DONE | a channel invalid > 3 steps | HOVER | | C12 |
| GOVERNED | platform, after the step: G5, G1c/G2c accuracy, GL1 > 50 ms or GL2 > 150 ms | LAND | hold zero velocity this step | P7, P9, P10 |
| RETREAT | platform, after the step: retreat > 3 s, or clearance broken while not retreating | LAND | | P8 |
| DONE | platform, after the step: held 2 s | LAND | | P11 |
| any airborne mode | platform, after the step: 25 s since airborne; output not finite | LAND | zero-velocity hold for the NaN case | P12, P13 |
| LAND, REFUSED | none (absorbing). Output `motors_off` once the floor ≤ cutoff for 3 steps, or the drone is still for 10 steps after `land_max_time` (8 s); platform backstop at 14 s | (stays) | slow descent, keeps the wall distance | C13, P14 |

## Properties you can read off the machine

- **FAULT is absorbing** (no outgoing edge), and so are LAND and REFUSED within FLIGHT.
- **Every flight ends.** Once in FLIGHT, the inner machine reaches LAND or REFUSED within 60 s (P6
  ends any airborne mode). It then raises `motors_off` within 14 s (P14), so T27 is taken within
  about 74 s. Faster exits always preempt this: the watchdog (T25) and the supervisor (T26).
  TOUCHDOWN then ends within 6 s (T29 or T30).
- **The only way into FLIGHT is through all of PREFLIGHT** (T9 → T15 → T17 → T21 → T23). Every
  PREFLIGHT failure returns to IDLE, disarmed, with a new token. A new mission therefore always
  needs a fresh START.
- **Leaving TAKEOFF is guarded by A9.** GOVERNED is reached only if A9 held at takeoff height
  (C3). HOVER returns to GOVERNED without re-checking A9 (C10), which is why a lost floor during
  TAKEOFF lands (C2) instead of going to HOVER.
- **Known gap, report F1:** during PREFLIGHT the outer machine has no guard on an external arm
  request or external setpoints until the final checks at the end of CONVERGE. See
  `../REPORT.md`.

## Transitions not drawn as edges

| Id | Why |
|---|---|
| T15, T17, T21 | moves between PREFLIGHT phases, which the diagram folds into one state |
| C13, P14 | produce the inner output `motors_off`, which outer edge T27 reads |
| A1, A2 | inputs from the link task: LAND (read by T10 and P2) and START (read by T9) |
| A3 | the watchdog in the sensor task (read by T25) |
| A4 | the firmware supervisor cutting the motors (read by T26 and T28) |
| A5 | an ASSERT reboots: drawn as the initial arrow into INIT |
