# InspectionDrone app (EECS 149, milestone 2)

The simulation's wall-following controller and its assume-guarantee (A-G)
contracts, flying on the real Crazyflie.

The drone takes off next to a wall on its **left**, checks that it has room
(A9), flies along the wall while two governors hold a standoff from the wall
and from the floor, and lands. Every 100 ms the contracts are evaluated on the
real sensor data; a violated assumption or guarantee triggers the response
listed in section 6. Everything runs on the STM32: no radio or USB link is
needed during flight.

Hardware: Crazyflie 2.1 (brushed), Flow deck v2, Multi-ranger deck, a Mac with
Bluetooth LE. **No Crazyradio and no debug probe are needed for anything:**

| Task | How |
|---|---|
| Flash / restore firmware | USB DFU (STM32 ROM bootloader), section 17 |
| Allow a flight, change settings | USB: `tools/ahover_usb.py set ...` or cfclient (`ahover.*`, `insp.*`) |
| Start | hand gesture over the Multi-ranger's up sensor |
| Flight | fully onboard (Kalman + PID + this app's velocity setpoints) |
| Live sensors, contract status and modes, console, remote land, **emergency stop** | Bluetooth LE from the Mac (`tools/ahover_ble.py`, section 10) or a phone (nRF Connect) |
| Flight data | onboard RAM log, downloaded after landing over Bluetooth or USB, plus an EEPROM summary |
| Checking a flight against the contracts | `tools/insp_check_flight.py` on the downloaded log; `tools/insp_plot_flight.py` draws it |
| Hardware validation, stage by stage | [HARDWARE_VALIDATION.md](HARDWARE_VALIDATION.md) |

Built against this repository at `2026.08-108-g153e78ec`, plus one addition to
the core firmware (`src/modules/src/range.c`, section 7).

> **Two images.** `make` builds a **bench** image that cannot fly (it never
> sends a setpoint and reverts any arming). `make AHOVER_FLIGHT=1` builds the
> **flight** image. The output file name says which one it is
> (`cf2_insp_bench.bin`, `cf2_insp_flight.bin`).

> **Not flown yet.** The code is unit-tested and flown in a model on the Mac,
> and both images build. Nothing in this revision has run on the drone.
> Section 20 is the order in which to change that; section 21 lists what is and
> is not verified.

---

## 1. Architecture

```
                 +----------------------- same C code -----------------------+
                 |  src/inspection/   the InspectionDrone core, byte for byte |
                 |  rangers -> margin estimator -> governors -> monitors ->   |
                 |  modes: TAKEOFF GOVERNED RETREAT HOVER DONE LAND REFUSED   |
                 +---------------^------------------------------+------------+
                     insp_hal_in_t (sensors)          insp_hal_out_t (velocity setpoint)
                                 |                               |
        +--- IN WEBOTS ----------+----------+      +--- ON THE DRONE (this app) ------------+
        | simulated sensors, GPS/IMU state, |      | ahover_hal.c   units, frames, time,    |
        | a copy of the example PID, fans,  |      |                land request, responses |
        | ground truth                      |      | ahover_*       platform: sensors,      |
        +-----------------------------------+      |                start, envelope, log,   |
                                                   |                Bluetooth, LEDs         |
                                                   | firmware       Kalman, PID, supervisor |
                                                   +----------------------------------------+
```

The core never calls a firmware function, and nothing outside `src/inspection/`
implements control or contract logic. One controller, one actuation path.

```
                         stabilizer task, 1 kHz (src/modules/src/stabilizer.c)
 IMU ─┐                 ┌───────────────────────────────────────────────────────┐
 Flow deck (PMW3901) ───┤ Kalman estimator ──> state (pos, vel, attitude)        │
 Flow deck ToF (VL53L1)─┘        │                                               │
                                 v                                               │
 commander (newest setpoint) ──> supervisor (may override) ──> PID ──> motors    │
          ^                        ^ tumble/e-stop/watchdog     only if allowed   │
          │ velocity setpoint      └──────────────────────────────────────────────┘
          │ every 100 ms
   this app (App Layer, 3 FreeRTOS tasks)
     AHV-SENS 10 Hz : reads sensors -> snapshot; wakes AHV-FLT; failsafe lander
     AHV-FLT        : one cycle per snapshot: state machine, and in FLIGHT
                      envelope check -> core step -> responses -> setpoint
     AHV-LINK       : app-channel commands (STATUS, INSP, LIVE, LAND) over BLE or USB

 Mac/phone ──BLE──> nRF51 ──syslink (UART)──> STM32 radiolink ──> CRTP
```

### What was kept, replaced and added (relative to the milestone-1 hover app)

| | |
|---|---|
| **Kept** (validated in the hover flights) | Start gesture, preflight gates, Kalman reset and convergence, arming, sensor acquisition, Bluetooth link and emergency stop, onboard log and USB download, EEPROM summary, LEDs, the bench/flight split, the envelope monitor |
| **Replaced** | The app's TAKEOFF / HOVER / LAND states and the firmware's high-level commander. The core's own modes fly the drone through body-velocity setpoints (`commanderSetSetpoint`) |
| **Removed from the platform**, because a contract now owns them | In-flight battery voltage and flow quality (A6); downward range lost (A2); left-side clearance (the wall channel); the fixed hover altitude band |
| **Added** | `ahover_hal.c` (adapter, response policy, flight cycle), `insp.*` parameters and telemetry, log records with the core's view of every step, failsafe lander, `insp_check_flight.py`, a driver timestamp in `range.c` |

### Files

```
src/
  inspection/            THE CORE, copied unchanged from the simulation (section 2)
  ahover_hal.c/.h        PURE: adapter between platform and core; the flight cycle
  ahover_safety.c/.h     PURE: preflight checks, envelope monitor, failsafe lander
  ahover_trigger.c/.h    PURE: start gesture detector
  ahover_ringlog.c/.h    PURE: record ring + download image format
  ahover_proto.c/.h      PURE: app-channel protocol encoding
  ahover_rangestats.c/.h PURE: per-sensor ranging statistics (diagnostics)
  ahover_config.h        tunables and limits of the platform (compile-time)
  ahover_types.h         states, reasons, snapshot, system status, flight envelope
  ahover_main.c/.h       appInit(), params + log groups "ahover" and "insp"
  ahover_sensors.c/.h    acquisition task (10 Hz), snapshot, runs the watchdog
  ahover_flight.c/.h     state machine task; calls the flight cycle, sends its command
  ahover_watchdog.c/.h   failsafe landing if the flight task stalls while airborne
  ahover_link.c/.h       app-channel command task
  ahover_summary.c/.h    last-session summary in EEPROM, log group "ahvLast"
  ahover_datalog.c/.h    ring storage (CCM + RAM), MEM_TYPE_APP handler
  ahover_actuator.h      the only arm/fly interface
  ahover_actuator_flight.c   supervisor + commander setpoints (flight image only)
  ahover_actuator_bench.c    simulation, keeps supervisor disarmed (bench image)
  ahover_led.c/.h        LED patterns
test/
  inspection/            the simulation's own unit tests of the core, unchanged
  test_ahover.c          platform modules
  test_hal.c             the adapter, and whole flights of a model drone
tools/
  ahover_ble.py              Bluetooth LE client (status, contracts, live records, console, log download,
                             ranges, diag, land, emergency stop)
  ahover_download_log.py     download the onboard log over USB; decodes it for both tools
  ahover_usb.py              the USB steps from the terminal: show, set parameters (incl. ahover.enable), watch
  insp_check_flight.py       check a downloaded flight against the contracts
  insp_plot_flight.py        draw a downloaded flight: modes, contract lanes, margins, velocities (one HTML page)
HARDWARE_VALIDATION.md       the staged procedure on the drone: commands, expected results, gates, record sheet
```

`ahover_` is the platform's prefix from milestone 1; it no longer means "hover".

## 2. The core

`src/inspection/` is `controllers_shared/c_based/inspection_reallife/` of the
simulation repository (`nilpatel-ucb/crazyflie-inspection-sim`) at commit
`acf2cb8`, **without a single changed byte**: the code that passed in Webots is
the code that flies. `make -C test` verifies this against
`src/inspection/CORE.sha256` and runs the simulation's own 76 unit-test checks
on the copy.

To change the controller or a contract: change it in the simulation, run its
tests and runs there, copy the files again, regenerate `CORE.sha256`
(`shasum -a 256 *.c *.h > CORE.sha256` in that directory) and run
`make -C test`. Do not edit the files here.

What one core step does (every 100 ms, `insp_step`):

1. **Read the sensors.** Left range = wall, down range = floor. A reading is
   rejected if it is out of range, the drone is tilted more than 35°, or (wall
   only) yawed more than 20° from the takeoff heading.
2. **Estimate the margins.** Tilt-corrected, median of the last three; invalid
   when the newest valid reading is older than 0.2 s.
3. **Govern.** `speed toward the surface = alpha × (margin − standoff)`,
   limited to ±0.3 m/s (wall) and ±0.2 m/s (floor). With an invalid margin the
   governor never commands motion toward that surface.
4. **Check the contracts** on the margins and commands just computed.
5. **Choose a mode** and output a body velocity (forward, toward the wall, up)
   and a yaw rate that pulls the heading back to the takeoff heading.

| Mode | Entered when | What the drone does |
|---|---|---|
| TAKEOFF | the flight starts | climbs at 0.3 m/s to 0.8 m above the floor |
| GOVERNED | takeoff ends with room: ≥ 0.85 m to the wall, ≥ 0.73 m to the floor (A9) | flies forward at `cruise` with both governors active: settles 0.5 m from the wall, 0.5 m above the floor |
| REFUSED | takeoff ends without that room | lands |
| RETREAT | a margin drops to 0.25 m (wall) or 0.23 m (floor) | backs away, still moving forward; back to GOVERNED at 0.4 m |
| HOVER | either margin invalid for more than 3 steps | stops; backs away from a surface last seen inside the standoff; back to GOVERNED when both readings return |
| DONE | `endX` reached | holds position |
| LAND | HOVER for 2 s, floor lost during takeoff, A6, **or the platform asks** | descends at 0.15 m/s; motors off for good on touchdown |

Numbers are the defaults of `insp_default_params()`.

## 3. The adapter (`ahover_hal.c`)

Each field of the core's input and where it comes from:

| `insp_hal_in_t` | Source on the drone | Conversion |
|---|---|---|
| `t` | FreeRTOS tick at the cycle | ms → s, relative to the start of the flight (keeps float precision) |
| `wall_range_m` | `range.left` (Multi-ranger, 10 Hz) | mm → m; 32767 (arrives as 32766) or > 4 m → "no reading" |
| `wall_stamp` | **`rangeGetUpdateTick(rangeLeft)`** (section 7) | time the driver published the value |
| `floor_range_m`, `floor_stamp` | `range.zrange` (Flow deck ToF, 40 Hz), `rangeGetUpdateTick(rangeDown)` | same |
| `roll`, `pitch`, `yaw` | `stateEstimate.roll/pitch/yaw` | deg → rad. Yaw is relative to the heading at the Kalman reset just before takeoff |
| `x` | `stateEstimate.x` − x at takeoff | distance flown along the takeoff heading |
| `vy_est` | `stateEstimate.vx/vy` (world frame) | rotated by yaw into the body frame |
| `vz_est` | `stateEstimate.vz` | – |
| `vbat` | `pm.vbat` | real, unlike the simulation's fixed 4.0 V |
| `flow_squal` | `motion.squal` | real, unlike the simulation's fixed 200 |

A direction the driver has never published reads 0 mm in the firmware's table;
the adapter reports it as "no reading" (the floor channel would otherwise accept
0 m as a valid height).

Output: `insp_hal_out_t` → `commanderSetSetpoint()` with `mode.x/y/z =
modeVelocity`, `velocity_body = true`, `mode.yaw = modeVelocity` (the same modes
as the CRTP velocity setpoints), once per core step. The firmware's velocity PID
(100 Hz) and attitude PID (500 Hz) track it. Body +y is left, toward the wall,
on both sides of the interface. `motors_off` → a null setpoint, repeated until
the supervisor reports "not flying" (a silent commander would make it lock).

The setpoint is sent at the highest commander priority, so a CRTP client cannot
take over in flight. The supervisor's emergency stop is not a setpoint and
always works.

Before a setpoint leaves, it is checked: non-finite → zero-velocity hold and a
landing; values are limited to ±1.0 / ±0.6 / ±0.6 m/s and ±90 °/s, which is
wider than anything the core can ask for with parameters inside their bounds,
so the limits never shape the control law.

**Open items of the simulation's hand-over (`SIM_TO_DRONE_reallife.md`,
marked [check] there), now answered from the firmware source:**

| Item | Answer |
|---|---|
| Floor range variable | `range.zrange`, mm, written by `zranger2.c` every 25 ms. It does **not** filter by sensor status (the Multi-ranger driver does), and its out-of-range values are ~8 m, not 32767 |
| Attitude variables and signs | `stateEstimate.roll/pitch/yaw` in degrees; pitch has the legacy inverted sign, which does not matter here (only `abs` and `cos` are used) |
| Velocity estimate frame | `stateEstimate.vx/vy` are world frame (`kalmanCoreExternalizeState`); rotate by yaw for body y |
| Setpoint modes | `modeVelocity` on x/y/z with `velocity_body = true`; yaw rate via `mode.yaw = modeVelocity`, `attitudeRate.yaw` in deg/s |
| Stopping the motors | null setpoint (all modes disabled, thrust 0) |
| Commander watchdog | `supervisor.c`: setpoint older than 0.5 s → level out, keeping the vertical setpoint; older than 2 s → motors off and **locked until reboot** |
| Firmware landing behaviour | none usable: the high-level commander's landing is a position trajectory on the state estimate. The core's LAND is used instead |
| Velocity controller integral and limits | x/y: kp 25, ki 1; commanded tilt limited to **20°**. z: kp 25, ki 15; integrator limit 5000, i.e. none short of full thrust. No tilt compensation of thrust in the PID |

## 4. Contracts on the real drone

| # | Contract | Assumes | Guarantees | On the drone |
|---|---|---|---|---|
| 1, 2 | Range sensors | reading in range and fresh; tilt ≤ 35°; yaw ≤ 20° (wall) | distance within 0.05 m (wall) / 0.03 m (floor) of the truth | Assumptions: **onboard, every step**. Guarantee: **not evaluable** without an external measurement |
| 3 | Margin estimate | – | median of recent readings; invalid when older than 0.2 s | unit tests |
| 5 | Governor (G5) | – | cap, max rate, full rate when far, prev, next | **onboard, every step**, and recomputed offline from the log |
| 6 | Flight response (G6) | wind within rating, battery, flow quality (A6) | moves at the commanded speed within 0.15 m/s | A6 **onboard** with real values. Wind is not sensed. G6: onboard **proxy** on the Kalman velocity, counted only |
| 9 | Whole drone | room at the start (A9), and the above | never within 0.2 m of wall or floor (G9) | A9 and G9 **onboard, on sensed margins**. On the true distance: **not evaluable** onboard |

As in the simulation, the monitors judge GOVERNED and RETREAT only; takeoff and
landing are outside the contracts and protected by the mode logic and the
platform envelope.

**What cannot be evaluated on the physical drone, onboard or from its log:**

- **Sensor accuracy (G1/G2)** and **clearance on the true distance (G9)**. The
  simulator knows the true positions; the drone only knows what its sensors
  say. So the onboard verdict `PASS` means *no guarantee broke on sensed data*.
  The real safety verdict needs motion capture, Lighthouse, or a tape measure
  and a camera, timestamp-aligned with the log.
- **True tracking error (G6).** The proxy compares the Kalman velocity with the
  setpoint. In the milestone-1 hover log the vertical velocity estimate swung
  ±0.28 m/s around a zero setpoint, against a tolerance of 0.15 m/s: expect
  misses. They are counted (`insp.trkW`, `insp.trkF`), not acted on, as in the
  simulation; use them to fit `track_err`.
- **Wind** (assumption of contract 6). A test condition: note the fan setting.
- **True yaw relative to the wall** (part of A1). Yaw is gyro-integrated from
  the takeoff heading; with the Flow deck it has no absolute reference.
- **Floor ranger status** (part of A2). The driver does not expose it.
- **Progress** (the paper's G2/G3). Not checked in the simulation either.

The verdict at the end of a flight (`insp.verdict`, printed, stored in EEPROM)
follows the simulation's rule, minus ground truth:

| Verdict | Meaning |
|---|---|
| PASS | reached the end; no onboard guarantee broken, all assumptions held |
| INCOMPLETE | the same, but the end was not reached (always the case with `cruise = 0`) |
| ASSUMPTION VIOLATED | no guarantee broken, but A9 or A6 failed, or a margin was invalid on at least one step under contract. The run is excluded, not failed |
| FAIL | G5 or sensed G9 latched |

Real sensors drop readings, so expect `ASSUMPTION VIOLATED` often; the
simulation's sensors never did. `insp.incW` / `insp.incF` say how many steps.

## 5. The platform around the core

### State machine

| State | What happens | Exits |
|---|---|---|
| INIT | wait IMU calibration, require Flow deck v2, Multi-ranger, Kalman, PID; initial convergence (non-fatal) | IDLE, or FAULT (≤ 30 s) |
| IDLE | disarmed (external arming reverted, stale external setpoint priority released). Gesture accepted only if `ahover.enable=1` and the gate checks pass. The core runs as a **preview** (below) | PREFLIGHT |
| PREFLIGHT | parameters latched → 5 s countdown → Kalman reset → convergence → final checks → arm → wait `canFly` | FLIGHT; any failure: disarm → IDLE, `enable` cleared |
| FLIGHT | **the core is in control.** Each cycle: envelope check → core step → responses → setpoint | TOUCHDOWN, FAULT |
| TOUCHDOWN | motors off; null setpoints until the supervisor reports not flying; disarm; hand the commander back | DONE, FAULT |
| DONE | disarmed, log frozen, verdict published, **no automatic repeat** | IDLE when `ahover.enable` is set again |
| FAULT | latched until reboot; the app sends no flight commands | – |

**Preview.** Outside a flight the same core runs on the live sensors with its
output discarded (`insp.flags` bit 7, `insp.mode` 255). `insp.wallM`,
`insp.floorM`, their validity bits and `insp.wallAge` / `insp.floorAge` are the
real, filtered values, so the sensing can be checked on the bench and the
drone positioned before a flight. The results of the last flight
(`insp.monW`, `insp.incW`, `insp.verdict`, ...) are not overwritten by it.

### Preflight checks (`src/ahover_config.h`)

Gate (before the gesture is accepted): IMU calibrated, both decks, Kalman,
PID, fresh sensor data, finite estimate, **USB unplugged** (flight image),
battery ≥ 3.80 V and not low, level (≤ 5°), on the ground (down range
≤ 0.15 m), front/back/left/right clear ≥ 0.30 m **with hold**, supervisor can
arm and is not tumbled/locked/crashed, **no external setpoint source active**,
**inspection parameters consistent** (`insp.cfgBits = 0`, section 8).

Final (after the Kalman reset): all of the above + up clearance ≥ takeoff
height + 0.5 m + estimate at origin (|x|,|y| ≤ 0.1 m, z ∈ [−0.1, 0.15] m) +
converged (spread of `kalman.varPX/PY/PZ` < 0.001 over ≥ 2 s, as in cflib) +
height variance `kalman.varZ` ≤ 0.01 m².

A9 itself is not checked on the ground: with the drone on the floor the left
beam's cone reaches the floor about 20 cm out. The core checks it at the top
of the takeoff and lands if it fails.

### Envelope monitor (in flight, must persist for the stated time) → the core lands

These bound the flight from outside the contracts. A condition a contract
covers is deliberately absent, so that each has one owner.

| Condition | Limit |
|---|---|
| sensor snapshot stale | > 500 ms |
| estimate not finite | immediate |
| **estimate jump** (filter reset/divergence) | > 0.10 m + 1 m/s × Δt between samples |
| **height variance** `kalman.varZ` | > 0.01 m² for 200 ms (a reset gives 1.0) |
| **hand/object above** (operator land) | up < 0.30 m for 200 ms |
| power manager reports low battery | 1 s |
| roll/pitch | > 40° for 300 ms (above the core's 35°, so the contract's own response comes first; the firmware never commands more than 20°) |
| **ceiling** | z > takeoff height + 0.3 m for 200 ms (the contracts bound how close the drone gets, not how high it climbs) |
| speed | > 1.0 m/s horizontal or vertical for 300 ms |
| **corridor geofence** (takeoff frame) | > 1.5 m sideways, > 0.5 m behind the start, > 0.5 m beyond `endX`, for 300 ms |
| **obstacle front / back / right** (above 0.15 m) | back, right < 0.30 m; **front < 0.30 m + 0.8 s × cruise** (0.70 m at 0.5 m/s), for 150 ms. Forward motion is not governed by a contract: this is the only thing between the drone and an end wall. The left side is the wall channel's |
| z vs tilt-compensated ToF | > 0.30 m for 1 s |
| **range sensor frozen** (above 0.15 m) | Multi-ranger or down ToF value unchanged > 1.5 s |
| estimator or controller switched | immediate |
| `ahover.land` / BLE LAND | immediate |
| takeoff height not reached | takeoff height / rate + 3 s |
| airborne time | > 60 s |

In flight → **FAULT** (app yields): supervisor tumbled/locked/crashed or not
`canFly`.

### Horizontal clearance before takeoff: flicker, hold and bench diagnostics

**Why the check flickered.** `multiranger.c` keeps only VL53L1 readings with
status `RANGE_VALID` and reports every other status (sigma fail, signal fail,
wrap-around, min-range clipped, …) as 32767 = "no target". It sets no distance
mode, timing budget or ROI, so each side sensor uses its full ~27° cone a few
cm above the floor. A weak or grazing target (the floor at a shallow angle, a
table edge, a cable, a thin or dark object) therefore alternates between "valid,
closer than 0.3 m" and "no target" from sample to sample.

**Hold (both images).** A direction becomes blocked on the first sample closer
than the clearance and is released only after reading ≥ clearance + 5 cm (or
no target) continuously for 1 s. This can only add blocked time
(`ahover.horizHeld`). `ahover_ble.py diag` tells floor echoes from real
objects (section 10.4).

**Bench images: diagnostic-only.** In bench images param `ahover.horizDiag`
(default **1**) makes the side clearance reported but not enforced
(`ahover.pfAdvisory`, console `[BENCH] diagnostic only`), before takeoff and in
the dry run. Set `horizDiag = 0` to test the landing. **Flight images have no
`horizDiag` parameter** and always enforce the check.

## 6. Safety responses

| Trigger | Detected by | Response |
|---|---|---|
| Wall or floor reading invalid, out of range or stale (A1/A2) | core | that governor stops closing at once; after 3 steps HOVER (backs away from a surface last seen inside the standoff); after 2 s LAND |
| Yaw > 20° or tilt > 35° (A1/A2) | core | the same: the readings count as invalid |
| Sensed margin ≤ d_min + eps | core | RETREAT at the fastest retreat speed, still moving forward; back to GOVERNED at 0.4 m |
| Battery < `vMin` or flow quality < `qMin` (A6) | core | LAND |
| Not enough room at the end of takeoff (A9) | core | REFUSED: lands, governed flight never starts |
| **G5** latched (cap, rate, full, prev or next) | core monitor → adapter | this step's setpoint is replaced by a zero-velocity hold, then LAND. The governor broke its own contract, so its command is not sent. Verdict FAIL |
| **G9** latched (sensed margin ≤ d_min) | core monitor → adapter | RETREAT is left to finish (at most 3 s), then LAND: landing against the surface would be worse. Verdict FAIL |
| G6 proxy miss | core monitor | counted; nothing else, as in the simulation |
| Controller output not finite | adapter | zero-velocity hold, then LAND. Never "motors off" in the air |
| Envelope trip (section 5), operator, mission time, DONE held | platform → adapter | LAND |
| Landing overran (no touchdown seen 5 s after the core's own limit) | adapter | motors off |
| Flight task stalled > 350 ms | failsafe in the sensor task | fixed slow descent with no horizontal motion; motors off when the down range reads ≤ 6 cm three times, or on a time limit |
| Tumble, emergency stop | firmware supervisor | motors already off → FAULT |

**One landing for every reason:** the core's LAND mode (fixed 0.15 m/s descent,
no horizontal motion, motors off on touchdown, needs neither ranger). The core
has no "land now" input, so the adapter sets its mode the way the core's own
`set_mode(LAND)` would (`ahoverHalRequestLand`); that is the only place where
core state is written from outside. The first reason to land wins and is
reported (`ahover.reason`). The red LED is on during RETREAT and HOVER, and
during any landing that is not the normal end of the mission.

The failsafe replaces the milestone-1 watchdog. Without it, a stalled flight
task would leave the last setpoint in force: the supervisor levels the drone
after 0.5 s but keeps the vertical speed, and after 2 s cuts the motors and
locks, wherever the drone is.

## 7. Hardware limitations found, and what was done about each

| Limitation | Evidence | Consequence / what was done |
|---|---|---|
| **The range drivers publish no timestamp.** | `range.c` stores a `uint16` per direction. In the milestone-1 logs 6–17 % of valid readings equal the previous one, with runs of 3–4 | The core's freshness rule (invalid after 0.2 s) cannot be inferred from value changes: it would call a still drone in front of a flat wall "stale", and a hung driver "fresh". **`rangeSet()` now records the tick, `rangeGetUpdateTick()` returns it** (`src/modules/src/range.c`, `range.h`: ~15 lines, the one change to the core firmware). Tested in the model: a frozen driver makes the margin invalid within 0.3 s; an unchanged but fresh value is not flagged |
| Wall data is older than in the simulation | The Multi-ranger task reads 5 sensors in turn every 100 ms; each measurement finished up to ~100 ms before it is read. The simulation assumed 30 ms | Age at use ≈ 0.1–0.2 s (the plan's error budget already assumed 0.2 s). The core now runs in the same cycle as the acquisition, which adds no further delay. `insp.wallAge` and the log record the *publish* age; the measurement's own age inside the driver is not observable |
| The firmware limits commanded tilt to 20° | `PID_VEL_ROLL_MAX`, `PID_VEL_PITCH_MAX` | Sideways force ≤ 0.36 × weight: the wind tolerance is far below the simulation's 10 m/s, and the 35° tilt assumption is never the binding limit. Start fan tests low |
| The vertical-speed integrator is unbounded in practice; no tilt compensation of thrust | `pid.c` `iLimit` 5000; output limit = full thrust | The simulation's fly-away after a gust is **not** prevented by the firmware. Ceiling monitor (takeoff height + 0.3 m) |
| Yaw has no absolute reference | Flow deck only. In the milestone-1 hover, yaw wandered to 15.6° (limit 20°) | "Yaw 0" is the heading at takeoff: **place the drone parallel to the wall.** A placement error becomes a constant drift the wall governor corrects; yaw drift is unobservable. A yaw kick at liftoff can make A9 refuse (the wall reading is invalid beyond 20°) |
| `x` is optical-flow odometry | Kalman, drifts with distance | `endX` is approximate. The front-clearance check is the backstop |
| The floor ranger's status is not exposed | `zranger2.c` passes `RangeMilliMeter` whatever the status | A2 "reading valid" reduces to the range window (0–2.5 m) |
| Side beams have a ~27° cone | datasheet; the pre-takeoff flicker above | At height h the cone meets the floor ~4.2 h out: at 0.5 m that is 2.1 m, consistent with the core's 1.9 m limit on wall readings. Do not lower the flight height without lowering `r_max_used` in the simulation first |
| The margin is measured from the sensor, not from the propellers | `sensor_offset` = 0; the propeller tips reach about 4 cm beyond the left sensor (measure it) | `d_min` 0.2 m is ~0.16 m of air on the wall side. Set `sensor_offset` in the simulation once measured |
| The core has no "land now" input, no takeoff time limit, no upper bound | `insp_step` signature; "flying away upward is not a failure by itself" (simulation overview) | Land request through the adapter; takeoff timeout and ceiling in the envelope |
| The commander needs a setpoint every 0.5 s, also on the ground after touchdown | `supervisor.c` | Sent every 100 ms; null setpoints continue until the supervisor reports not flying |
| A6 thresholds are instantaneous | core | Hover log: battery 3.57–3.70 V under load (limit 3.2 V); flow quality 74–153 at 0.3 m but 34–53 in the first 5 cm (limit 30; not judged below 0.1 m). A single low sample lands the drone. Watch both on your floor before lowering anything |
| RAM | 6.7 kB spare of 128 kB, CCM 0.5 kB of 64 kB | The log holds 350 records = 35 s; older records are overwritten |
| Bluetooth is slow and poll-driven | The drone sends one packet for each packet it receives, at most ~31 bytes, 15–30 times a second (section 10.1) | Enough to watch a flight (a few records a second) and to fetch the log afterwards (about half a minute). Not a replacement for the onboard log: only that has every step |
| Bluetooth range is short | The nRF51 transmits at −16 dBm (`ble.c`) | A few metres. Keep the Mac near the flight; at the far end of a long wall the link, **and with it the emergency stop**, may be gone. The flight itself does not notice |

## 8. Parameters

Set over USB (`tools/ahover_usb.py set group.name=value`, or cfclient) before the flight; latched (and clamped) when the
gesture is accepted; reset on reboot.

### Group `insp` (mission and contracts)

| Param | Default | Range | Meaning |
|---|---|---|---|
| `cruise` | **0** | 0–0.6 | forward speed m/s. 0 = stay at the takeoff point. The simulation used 0.5 |
| `endX` | **2.0** | 0.2–10 | distance m at which the core holds position (DONE). The simulation used 9.0 |
| `missionS` | **10** | 1–50 | s after takeoff at which the platform lands |
| `doneHoldS` | 2 | 0–10 | s to hold the end position before landing |
| `tkoffH` | 0.8 | 0.3–1.5 | floor margin m at which takeoff ends and A9 is checked |
| `upRate`, `downRate` | 0.3, 0.15 | 0.1–0.5 | takeoff and landing rate m/s |
| `alpha` | 1.0 | 0.2–3 | governor gain 1/s, both channels |
| `wDMin`, `wBuf`, `wRate` | 0.2, 0.3, 0.3 | 0.1–1, 0.05–1.5, 0.05–0.5 | wall: d_min m, buffer m (standoff = sum), fastest approach/retreat m/s |
| `fDMin`, `fBuf`, `fRate` | 0.2, 0.3, 0.2 | same | floor |
| `vMin` | 3.2 | 3.0–3.7 | A6 battery V |
| `qMin` | 30 | 0–150 | A6 flow quality |
| `psiMax` | 20 | 5–45 | A1 yaw limit, degrees |

Bold defaults are the platform's, chosen small for first flights
(`ahover_config.h`; `make INSP_CRUISE=0.3 INSP_END_X=3 INSP_MISSION_S=15`
changes them at build time). Everything else is `insp_default_params()`: with
`cruise = 0.5` and `endX = 9` the parameter set is the simulation's, field for
field (tested).

A set that contradicts itself blocks the start (`pfFailed` bit 17,
`insp.cfgBits`):

| Bit | Problem |
|---|---|
| 0 | `tkoffH` below the floor's D_FREE (`fDMin + fBuf + fRate/alpha + 0.03`): A9 could never hold |
| 1 | the wall's D_FREE (`wDMin + wBuf + wRate/alpha + 0.05`) beyond 1.85 m: the wall cannot be both far enough and in sensor range |
| 2, 3 | wall / floor buffer below twice the sensor error: RETREAT would start at the standoff |
| 4 | the RETREAT exit margin is not above both RETREAT entry margins. There is **one** exit margin for both channels: `min(0.4, d_min + ⅔ buffer)` over the two. Lowering one standoff a lot while the other keeps its `d_min` trips this |
| 5 | the core's step period is not the platform's 100 ms |

### Group `ahover` (platform)

| Param | Default | Meaning |
|---|---|---|
| `enable` | 0 | 1 = accept the start gesture. Cleared at takeoff, on any abort, in FAULT |
| `land` | 0 | 1 = land now / cancel preflight (self-clearing); same as BLE LAND |
| `vbatTakeoff` | 3.8 | minimum resting voltage to start, V |
| `clearHoriz` | 0.3 | side clearance m (section 5) |
| `geofence` | 1.5 | sideways corridor limit m (0.2–3.0) |
| `varZMax` | 0.01 | m², height-variance limit (0.0001–0.25) |
| `flightBuild` | – | read-only: 1 flight image, 0 bench image |
| `testStall` | 0 | bench images only: 1 = stall the flight task 1 s during a dry run (failsafe test) |
| `horizDiag` | 1 | bench images only (section 5) |

## 9. Telemetry

### Log groups (cfclient over USB, on the ground)

`insp` — the core's view of the latest step:
`mode` (0 TAKEOFF, 1 GOVERNED, 2 HOVER, 3 RETREAT, 4 LAND, 5 DONE, 6 REFUSED,
255 not flying), `flags` (bit 0 wall valid, 1 floor valid, 2 A9 checked, 3 A9
ok, 4 A6 violated, 5 motors off, 6 landing requested by the platform, 7
preview), `wallM`, `floorM`, `wallCmd`, `floorCmd`, `vx`, `vy`, `vz` (setpoint
sent), `x`, `monW`, `monF` (1 = violated, latched: bit 0 cap, 1 rate, 2 full,
3 prev, 4 next, 5 clearance), `verdict` (0 none, 1 PASS, 2 INCOMPLETE,
3 ASSUMPTION VIOLATED, 4 FAIL), `cfgBits`, `incW`, `incF`, `trkW`, `trkF`,
`retreats`, `hovers`, `stepUs`, `stepUsMax` (duration of a cycle, µs),
`wallAge`, `floorAge` (ms), `minWall`, `minFloor` (smallest sensed margin under
contract, −1 = none).

`ahover` — platform status: `state`, `reason`, `pfPhase`, `trigger`, `pfFailed`
(failing `AHOVER_PF_*` bits, `ahover_safety.h`), `rangeValid`, `samples`,
`snapAge`, `recCount`, `airMs`, `flags`, `pfAdvisory`, `horizRaw`, `horizHeld`.
Reason codes: `AHOVER_REASON_LIST` in `src/ahover_types.h` (0-based).

`ahvLast` — last session, from EEPROM: `valid`, `state`, `reason`,
`flightBuild`, `flights`, `records`, `airMs`, `maxZ`, `minVbat`, `maxDrift`,
`maxTilt`, `verdict`, `mode`, `minWall`, `minFloor`.

### Onboard log

A session starts when the gesture is accepted and is frozen 2 s after DONE,
FAULT or an aborted preflight. **One 60-byte record per core step** (10 Hz):
time, state, reason; the six ranges; flow quality; position, velocity,
attitude; battery; and the core's view of that step: mode, flags, both margins,
both governor commands, the setpoint sent, the monitor bits and the age of the
wall and floor readings. The **parameter set the flight used** is stored with
it. 350 records = 35 s; when full the oldest are overwritten.

```sh
python3 tools/ahover_ble.py --address <ADDR> log --csv f1.csv --raw f1.raw   # over Bluetooth, no cable
python3 tools/ahover_download_log.py --raw f1.raw --csv f1.csv               # or over USB
python3 tools/insp_check_flight.py f1.csv                                    # either way: f1.json has the parameters
python3 tools/insp_plot_flight.py f1.csv --open                              # the same judgements, drawn over time
```

Download **before** power-cycling: the log is in RAM. Plugging USB in does not
reset the STM32. Both ways read the same memory through the firmware's own
memory service and produce the same files (tested: identical bytes). While the
drone is flying the firmware refuses to hand out the records, over either
link.

### Live view over Bluetooth

```sh
python3 tools/ahover_ble.py --address <ADDR> live --csv live.csv     # every sensor + the core's view
python3 tools/ahover_ble.py --address <ADDR> monitor                 # status, contracts, ranges, console
python3 tools/ahover_ble.py --address <ADDR> console                 # the firmware's console text
```

`live` shows the record the flight task produced in its latest cycle: the
same 60 bytes that go into the log, decoded by the same code, so the columns
are those of a downloaded log. It exists whether or not a session is
recording; on the ground it carries the perception preview. The link carries
a few records a second of the ten the core produces: **for checking a flight,
download the log.**

`console` prints what the firmware prints (`core: GOVERNED -> RETREAT ...`,
the A9 result, the reason for a landing, the verdict), first the text that
queued up before the connection, then new text as it comes.

`insp_check_flight.py` is the counterpart of the simulation's
`check_trace_reallife.py`. From the log it reports the mode timeline; A9, the
inconclusive steps, A6; sensed clearance against d_min; the governor guarantees
**recomputed independently** from the logged margins and commands and compared
with what the onboard monitors latched; the G6 proxy statistics; whether every
setpoint is what its mode says; and the data ages. It ends with the verdict on
sensed data and a reminder of what needs an external measurement. The CSV uses
the simulation's column names (`mode`, `wall_margin`, `wall_cmd`, `vy_out`, …)
where the meaning is the same.

`insp_plot_flight.py` draws the same log as one self-contained page
(`f1.html`, no network, no extra Python packages): the controller mode over
time; one lane per contract (A9, A1, A2, A6, G5 and G9 per channel, G6), thin
where it held and a block where it did not; both margins against d_min, the
standoff and the A9 distance; the setpoint sent against the velocity estimate;
position along the wall; roll, pitch, yaw; battery and flow quality against
the A6 limits; the age of the readings. The judgements are the checker's
(`annotate()` in `insp_check_flight.py`), so the picture and the text report
cannot disagree. Point at the plot to read one step; "Table view" lists every
step.

### Over USB, from the terminal

```sh
python3 tools/ahover_usb.py show                         # image, state, failing checks, parameters, last flight
python3 tools/ahover_usb.py set insp.missionS=5 insp.cruise=0
python3 tools/ahover_usb.py set ahover.enable=1          # allow one start: over the cable only
python3 tools/ahover_usb.py watch --csv bench.csv        # the core's view, 10 Hz (Stage 1)
```

The same things cfclient does on `usb://0`, without cfclient: parameters are
set and read back, the consistency check (`insp.cfgBits`) is shown in words,
and `watch` prints the log group `insp` beside attitude, battery and flow
quality. `ahover.enable` is deliberately not offered by the Bluetooth tool.

### LEDs

Front-right **green** = status, front-left **red** = warning.

| Pattern | Meaning |
|---|---|
| green blip every 2 s | idle, start not enabled |
| green 1 Hz | ready: do the gesture |
| red 1 Hz | enabled, but a gate check fails (`ahover.pfFailed`) |
| green solid while hand is above | gesture held: pull the hand away now |
| green fast blink | countdown / preflight: step back |
| green solid | flying, contracts in force or normal landing |
| green + red solid | RETREAT or HOVER, or a landing for a safety reason |
| green double blink | done, landed, disarmed |
| red fast blink | FAULT (reboot required) |

The firmware's own patterns keep running (front-right red "alive" blink, blue
charging LED). While a Bluetooth client is polling, the firmware's link LEDs
(front-left green/red) flicker with the traffic and can mask the red patterns;
the BLE lines show the same information.

## 10. Bluetooth LE (no Crazyradio)

### 10.1 What the nRF51 firmware 2022.03 provides

Checked in the `crazyflie2-nrf-firmware` sources at tag `2022.03` (your
release bundle `firmware-cf2-2022.03.zip` pairs STM32 2022.03 with nRF51
2022.03):

* BLE is built in by default (`BLE ?= 1`, Nordic S110 SoftDevice) and enabled
  at boot. It advertises as **"Crazyflie"** every 125 ms, never times out.
* GATT service `00000201-1c7f-4f9e-947b-43b7c00a9a08` with **three
  characteristics** (`src/ble/ble_crazyflies.c`):

  | | UUID | Does |
  |---|---|---|
  | "crtp" | `00000202-…` | write one whole CRTP packet (≤ 20 bytes), acknowledged. Notifies every packet coming back **cut to 20 bytes** |
  | "crtpup" | `00000203-…` | segmented writes, with or without acknowledgement |
  | "crtpdown" | `00000204-…` | notifies every packet coming back **complete**, as one or two segments: `[0x80 \| pid<<5 \| length−1]` + 19 bytes, then `[pid<<5]` + the rest |

  The milestone-1 tool used "crtp" only, which is why every reply had to fit
  19 bytes. The tool now writes to "crtp" and listens on "crtpdown", so
  full-size packets (31 bytes) come back: the firmware's memory service and
  its console can be used as they are. `--legacy` listens on "crtp" instead,
  and the tool falls back to it by itself if nothing arrives on "crtpdown".
* No pairing or passkey needed. One connection at a time. Connection interval
  20–40 ms, supervision timeout 4 s. **Transmit power −16 dBm**: a few metres.
* The nRF51 holds one packet from the Mac at a time and does not check
  whether a notification could be queued. Either can therefore be lost; every
  request of the tool can be repeated, and is.
* BLE is switched off for the rest of the session only if a Crazyradio (ESB)
  packet is received, or if the STM32 sends a peer-to-peer radio broadcast.
  Without a Crazyradio, and with this app (no P2P), that never happens.
* Received packets go to the STM32 as `SYSLINK_RADIO_RAW`, exactly like radio
  packets.

Two properties of the STM32 side (`radiolink.c`, `crtp.c`) shape everything:

* **One packet down for each packet up.** The drone never sends on its own;
  the reply to a request leaves when the *next* packet arrives. Hence the
  polling with the null packet `FF`, and a ceiling of 15–30 packets a second.
* **Console text queues up while nobody listens**, up to 200 packets; newer
  text is dropped. After connecting, that backlog comes out first, one packet
  per poll: several seconds after a flight. Until it is out, the drone has no
  room for replies and drops them. The tool skips through it first ("skipped
  N packets"), except for `estop`, `land` and `monitor`, which act at once.

### 10.2 Compatibility with this STM32 firmware

* `SYSLINK_RADIO_RAW` handling in `radiolink.c` is unchanged since 2022.03
  apart from counters. The 2022.03-era assert on a full radio queue is now
  optional and **off** in this build, so stray BLE packets cannot crash it.
* The new STM32 sends `SYSLINK_RADIO_READY` at boot; nRF51 2022.03 ignores it
  and has the radio/BLE on from the start. The STM32 does not wait for an ACK.
* **CRTP listens to one link only.** When a client opens the USB link
  (cfclient/cflib over USB), BLE packets are ignored until USB is unplugged
  (`usb.c` switches back to the radio link on disconnect). In flight USB is
  unplugged, so BLE works. For bench tests over BLE, unplug USB.
* Not testable here without the drone: `tools/ahover_ble.py scan` on your Mac
  confirms that your drone advertises (Stage 2).

### 10.3 Commands

| Action | CRTP packet (hex) | Handled by |
|---|---|---|
| **Emergency stop** (motors off immediately, latched until power-cycle) | `91 03` | firmware supervisor (works even if the app has hung) |
| Land / cancel preflight | `D2 41 02` | this app (same as `ahover.land = 1`): the core's LAND mode |
| Status request | `D2 41 01`, then poll with `FF` | this app (19-byte reply, `ahover_proto.h`) |
| Ranges request | `D2 41 03`, then poll | this app: six distances, validity, blocked masks |
| Sensor statistics | `D2 41 04 <0..5>` / reset `D2 41 05` | this app: per-sensor counters (every sample) |
| Contract status | `D2 41 06`, then poll | this app: core mode, margins, governor commands, monitor verdicts (`ahoverInspMsg_t`) |
| Latest log record | `D2 41 07 <offset> <len>`, then poll | this app: the newest 60-byte record in pieces of ≤ 26 bytes. Offset 0 takes a snapshot; each reply names its snapshot and offset, so pieces are never mixed |
| Flight log | `41 <id> <addr 4> <len>` (CRTP port 4), then poll | **firmware** memory service, unchanged: the same read cflib does over USB. ≤ 24 bytes per packet. Refused for the records while flying |
| Console text | – (arrives with the polls) | **firmware** console, port 0 |
| Emergency-stop watchdog (optional dead-man) | `91 04` every < 1 s | firmware supervisor |
| Poll (lets queued replies out) | `FF` | ignored by the firmware |

The STM32 only sends a reply when it receives a packet, hence the polling.
Latency of a command: one BLE connection interval (20–40 ms) + syslink +
supervisor update (25 Hz), roughly 50–100 ms.

Rates to expect (from the connection interval; not measured on the drone
yet): `monitor` about 4 screens a second; `live` 3–8 records a second; a log
download 400–800 bytes a second, so 15–45 s for a flight (only the slots that
hold records are fetched).

### 10.4 Mac tool

```sh
python3 -m pip install bleak
python3 tools/ahover_ble.py scan                   # note your drone's address
python3 tools/ahover_ble.py --address <ADDR> status --watch
python3 tools/ahover_ble.py --address <ADDR> insp --watch --csv insp.csv
python3 tools/ahover_ble.py --address <ADDR> live --csv live.csv        # all sensors + the core's view
python3 tools/ahover_ble.py --address <ADDR> console                    # the firmware's console text
python3 tools/ahover_ble.py --address <ADDR> log --csv f1.csv           # the flight log, after landing
python3 tools/ahover_ble.py --address <ADDR> ranges --watch --csv ranges.csv
python3 tools/ahover_ble.py --address <ADDR> diag --seconds 20
python3 tools/ahover_ble.py --address <ADDR> monitor          # SPACE = e-stop, l = land, q = quit
python3 tools/ahover_ble.py --address <ADDR> land
python3 tools/ahover_ble.py --address <ADDR> estop
```

Use `--address` in the lab: every Crazyflie advertises the same name, and the
tool refuses to guess if several are in range. Only our app answers `status`,
which confirms you are connected to your own drone. macOS asks for Bluetooth
permission for Terminal/VS Code on first use.

`monitor` shows four lines: app status (failing checks by name); the
contracts (`GOVERNED  wall  0.612 m  cmd +0.11  floor  0.498 m  cmd +0.00 ...`,
with `!` after a margin that is invalid, the latched monitors, and the last
flight's verdict); the six distances, e.g. `L  254 ok<CLR` (valid, closer
than the clearance), `B  --- nt` (no target), plus `now:` / `held:` blocked
directions; and the newest console line. **SPACE and `l` are acted on the
moment the key arrives**, not when the display next comes round, and the
emergency stop goes out by both ways in ("crtpup" unacknowledged, then "crtp"
acknowledged). On the ground the contract line shows the perception preview, so
you can read the wall margin while placing the drone. `ranges` prints the same
line per reading (optionally to CSV). `diag` resets onboard per-sensor
counters, collects every sample for N seconds (the 4 Hz poll alone would miss
short events), then prints per sensor: samples, valid %, blocked count,
valid/no-target flips, spikes (> 100 mm jumps), min/max, and a verdict:
INTERMITTENT RETURN, NOISE AT THE LIMIT, ISOLATED SPIKES or OBSTACLE.

`monitor --deadman` additionally sends the supervisor's emergency-stop watchdog
(every 0.3 s, on its own schedule, whatever the display is waiting for):
if the program exits or Bluetooth drops, the motors stop within 1 s (latched).
With the −16 dBm radio, "Bluetooth drops" includes the drone flying out of
range.
That is a reasonable fail-safe for 0.3 m flights inside an enclosure, not for
1 m over a hard floor. On the ground it only means a reboot.

### 10.5 Phone fallback

With **nRF Connect for Mobile** (free, Nordic Semiconductor; iOS/Android):
connect to "Crazyflie", open service `00000201-1C7F-…`, characteristic
`00000202-1C7F-…`, and write the byte array `9103` (emergency stop) or `D24102`
(land). Save them as presets. Only one central can be connected, so use either
the phone or the Mac. **Do not use the official Crazyflie phone apps** with this
firmware: they stream joystick setpoints (section 10.6).

### 10.6 Can Bluetooth interfere with the flight?

| Event | Effect on the STM32 | App response |
|---|---|---|
| BLE connect / disconnect | none (no CRTP packets) | – |
| Status / contract / live polling, LAND | handled by AHV-LINK at priority 1, below the flight and sensor tasks (2) and the stabilizer (5); replies are queued without waiting and dropped if there is no room | – |
| Log download | firmware memory task at priority 1. While FLIGHT or TOUCHDOWN the app's handler refuses the records (the header and parameters stay readable) | – |
| Emergency stop `91 03` | supervisor → locked, motors off | FAULT |
| **Streamed setpoints** (CRTP port 3/7, e.g. official phone apps, a gamepad in cfclient) | on the ground they take the commander and keep it until relaxed. In flight the app sends at the highest commander priority, so they are **ignored** | on the ground: start blocked; the priority is released after 2 s without setpoints. In flight: none needed |
| High-level commands from a client (port 8, e.g. takeoff) | rank below the app's setpoints: ignored in flight | – |
| Parameter writes (e.g. `kalman.resetEstimation`, `stabilizer.controller`) | estimator reset / controller switch | estimate jump / variance / switch checks → LAND |
| Arming command from a client | supervisor armed | reverted outside a flight session |

The tool and the phone presets send only the packets in 10.3. After landing
the app hands the commander back (`commanderRelaxPriority`), so cfclient works
again without a reboot.

**What Bluetooth does not protect against.** The link has no pairing, and it
carries every CRTP service of the stock firmware, not just this app's. Any
central in range that connects (one at a time, so not while your `monitor`
is connected) can do what a Crazyradio could: write parameters, send the
emergency stop, or crash the firmware (for example, `mem.c` ASSERTs, which
stops the motors and reboots, on a memory request with an id it does not
have). That is how the Crazyflie is built and nothing in this app changes it.
The tool here uses only memory ids the drone itself lists, and the self-test
fails if it ever does otherwise. Keep `monitor` connected during flights: it
occupies the one connection.

## 11. No dependence on radio, USB or keepalives

* Setpoints are generated onboard, one per core step. The supervisor's
  commander watchdog (0.5 s / 2 s) is fed by them; if the flight task stops,
  the failsafe in the sensor task takes over.
* The supervisor's emergency-stop watchdog is inactive until a client sends
  `91 04`; the app and the tools never do (unless `--deadman`).
* Console output (`DEBUG_PRINT`), parameter-change notifications and app-channel
  replies use non-blocking queue sends (`crtpSendPacket`, no wait): with no
  link, or a full queue, they are dropped. The flight task never waits for the
  link.
* Everything a Bluetooth client can ask for is served by tasks below the
  flight task's priority (AHV-LINK and the firmware's memory task at 1,
  against 2), from data the flight task has already published; the one lock
  they share with it is held for a single 60-byte copy.
* Losing BLE (range, Mac asleep) has no effect on the flight. Neither has
  using it: no setpoint, parameter or contract input can arrive that way. The
  only things a client can change are the two a hand above the drone can
  also do, land and (through the firmware supervisor) stop.

## 12. Timing and bounded execution times

| Item | Value |
|---|---|
| Core step period T | 100 ms: one sensor sample (`vTaskDelayUntil`), one cycle of the flight task, woken by the sample |
| Cycle duration | to be measured on the drone: `insp.stepUsMax` (Stage 1). The core is ~3 kB of code with no loops over data; expect well under 1 ms |
| Setpoint in force | from one step to the next; the firmware's PIDs run at 100 / 500 Hz in between |
| Data age at the step | wall: 0–100 ms since the driver published it, plus the measurement's own age; floor: 0–25 ms |

| Phase | Bound (defaults / worst case with param limits) |
|---|---|
| INIT | ≤ 20 s for IMU calibration, ≤ 30 s overall → IDLE or FAULT |
| PREFLIGHT | ≤ 25 s (5 s countdown + 0.3 s + ≤ 10 s + ≤ 2 s arm) → FLIGHT or IDLE |
| Core TAKEOFF | ≤ `tkoffH / upRate` + 3 s: 5.7 s / 18 s, then the core lands |
| Mission | `missionS` after takeoff: 10 s / 50 s; DONE is held `doneHoldS` |
| Airborne cap | 60 s after the first setpoint → the core lands (independent of the above) |
| Core LAND | 0.15 m/s: from the ceiling (1.1 m) 7.3 s. Without the floor ranger: motors off 9 s after the landing started, once the vertical speed has been zero for 1 s. Backstop: 14 s |
| TOUCHDOWN | ≤ 6 s → DONE (disarmed) or FAULT |
| Flight task stall | failsafe after 0.35 s; its descent ends in ≤ 10.3 s |
| **First setpoint → motors off** | **≈ 17 s nominal (default mission); ≤ 74 s worst case** |
| IDLE, DONE, FAULT | unbounded by design; disarmed, no flight commands |

## 13. Start and landing gestures: accidental activation and failure

| Scenario | Outcome |
|---|---|
| Hand passes over the drone briefly (< 1 s) | ignored |
| Drone under a table / shelf (covered > 3 s), then pulled out | lockout, no start |
| Operator leans over during the 5 s countdown | cancel (≥ 0.2 s covered), `enable` cleared, gesture locked out |
| Drone picked up or placed by hand | gate fails (not level / not on ground): gesture not evaluated |
| Start without the USB enable step | impossible (`enable` resets to 0 at boot and is cleared by every flight or abort) |
| USB still plugged in (flight image) | gate fails: no start |
| Up sensor dead (always "no target") | gesture never fires; in flight the hand-land gesture would be unavailable → use BLE land / e-stop |
| Up sensor stuck "close" | lockout; the final check requires up clearance before arming |
| Flying under a low object | up < 0.3 m → the core lands (safe direction) |
| Hand used to land near spinning props | use a clipboard or BLE land instead |
| Multiple drones, BLE land/e-stop to the wrong one | tool requires `--address` when several are in range; check `status` first |

## 14. Fault handling

| Problem | Detected by | Response |
|---|---|---|
| Left or down reading "no target" / out of range | core (A1/A2) | governor stops closing → HOVER → LAND |
| Multi-ranger or ToF driver task hung (nothing published) | core, through the update time: stale after 0.2 s | the same; the platform's frozen check then lands at 1.5 s |
| Sensor measuring nothing new (same value published) | platform, unchanged > 1.5 s | LAND |
| Front / back / right / up reading "no target" | – | treated as clear (nothing in range) |
| Very close object (< ~4 cm) or weak target | driver reports "no target" | wall: counts as an invalid reading (HOVER); other sides: not detected, a limitation of `multiranger.filterMask` |
| Weak/grazing echo flickering before takeoff | preflight hold | start blocked until clear ≥ 1 s; `diag` names the sensor |
| Dead up sensor | gesture needs valid close readings | no start |
| Poor flow texture | core (A6), `squal` < 30 once above 0.1 m | LAND |
| Low battery | < 3.8 V resting: no start. In flight: core (A6) < 3.2 V; power manager low | LAND |
| Sensor task stalled | snapshot > 0.5 s old; the core sees the readings go stale | LAND |
| Flight task stalled | failsafe in the sensor task | failsafe landing |
| Both app tasks stalled | supervisor: setpoint older than 2 s | motors off, locked. Also: BLE emergency stop, tumble cut-off |
| Drift along or away from the wall | corridor geofence, speed 1 m/s, front/back/right clearance | LAND |
| Drift toward the wall | wall channel | governor, RETREAT |
| Climbing away | ceiling | LAND |
| Estimate NaN / jump / large height variance / mismatch with ToF | envelope monitor | LAND |
| Kalman reset by the firmware's own out-of-bounds supervisor | jump + variance checks | LAND |
| Estimator or controller switched | status check | LAND |
| External setpoints | commander priority | on the ground: start blocked. In flight: outranked |
| Tumble / emergency stop | supervisor (motors already off) | FAULT |
| Firmware assert | `assertFail()` stops motors and reboots | after reboot `enable = 0`: stays idle |

Known limitation: with only optical flow, x/y drift of the *estimate itself*
is not observable. Toward the wall the left ToF sensor is the independent
check (it is what the contract uses); in the other directions the side sensors
are. Fly inside a contained area (section 19).

## 15. Build and test (macOS)

```sh
# from this directory
make -C test                # host tests (no hardware): see section 21
make -j8                    # bench image  -> cf2_insp_bench.bin
make -j8 AHOVER_FLIGHT=1    # flight image -> cf2_insp_flight.bin
make -j8 AHOVER_FLIGHT=1 INSP_CRUISE=0.3 INSP_END_X=3.0   # optional compile-time mission defaults
```

Prerequisites: Arm GNU toolchain, `dfu-util`, GNU `coreutils`/`gnu-sed`
(`brew install --cask gcc-arm-embedded`, `brew install dfu-util coreutils
gnu-sed`). Python: `cflib` (log download), `bleak` (Bluetooth).

Out-of-tree apps are built by `tools/make/oot.mk`: the whole firmware plus this
directory into `./build`; `app-config` is merged into `build/.config`
(`CONFIG_MOTORS_REQUIRE_ARMING=y`, idle thrust 0: only the app arms, and armed
motors stay still until flight).

## 16. Firmware compatibility: STM32 (this repo) vs nRF51 2022.03

The two chips only talk over syslink (UART). Checked against the nRF51
2022.01/2022.03 sources and `git diff 2022.03 HEAD` here:

* Battery/USB flags: same meaning on both sides (bit 0 charging, bit 1 USB). ✔
* Battery stream: nRF51 2022.03 sends it unconditionally; the new
  `BATTERY_AUTOUPDATE` request is ignored. ✔
* New STM32 → nRF51 messages (`RADIO_READY`, `DECKCTRL_DFU`, `STM_OFF`,
  `DEBUG_PROBE`) are ignored by nRF51 2022.03. ✔
* Deck detection (1-wire over syslink) unchanged. ✔
* Bluetooth CRTP path unchanged (section 4.2). ✔
* Lost with the old nRF51: STM32 self power-off, DeckCtrl deck DFU. Unused.
* Residual risk: not a combination Bitcraze tests. Stage 1 verifies battery,
  USB state, deck detection and Bluetooth before anything flies.
* CRTP protocol 5 → 13: use a current cfclient/cflib.

Without a Crazyradio the nRF51 stays at 2022.03 (USB DFU reaches only the
STM32). That is fine for this app.

## 17. Back up, flash and restore the STM32 over USB DFU

The image goes to `0x08004000`, after Bitcraze's bootloader
(`0x08000000–0x08003FFF`), which is not touched. **Never flash an app image to
`0x08000000`.**

Enter DFU mode: USB cable in the Mac but not yet in the drone; battery
disconnected; hold the power button while plugging in; keep holding ~5 s until
the blinking reaches the second, slower rate (1 Hz); release.

```sh
dfu-util -l      # must list a device with ID [0483:df11]

# one-time backup of the whole 1 MB flash (bootloader + 2022.03 firmware)
mkdir -p ~/cf_backup && cd ~/cf_backup
dfu-util -d 0483:df11 -a 0 -s 0x08000000:1048576 -U cf2_stm32_full_backup_2022.03.bin
xxd -s 0x4000 -l 8 cf2_stm32_full_backup_2022.03.bin   # expect: ffff 0120 ...

# flash (DFU mode again), from this directory
make dfu                      # cf2_insp_bench.bin
make dfu AHOVER_FLIGHT=1      # cf2_insp_flight.bin
# which is: dfu-util -d 0483:df11 -a 0 -s 0x08004000:leave -D cf2_insp_<bench|flight>.bin
```

Unplug USB, connect the battery, switch on. (`dfu-util` may print "Invalid DFU
suffix signature"; expected for `.bin` files.)

The milestone-1 hover firmware is a different program. Its images
(`cf2_ahover_bench.bin`, `cf2_ahover_flight.bin`) are no longer built by this
tree; if you kept them, flashing one the same way brings the validated hover
back. To rebuild it, check out commit `153e78ec`.

Restore the original firmware, either from the backup:

```sh
cd ~/cf_backup
dd if=cf2_stm32_full_backup_2022.03.bin of=cf2_stm32_fw_2022.03.bin bs=16384 skip=1
dfu-util -d 0483:df11 -a 0 -s 0x08004000:leave -D cf2_stm32_fw_2022.03.bin
```

or from the official release (its STM32 image is also linked for 0x08004000):

```sh
curl -LO https://github.com/bitcraze/crazyflie-release/releases/download/2022.03/firmware-cf2-2022.03.zip
unzip firmware-cf2-2022.03.zip cf2-2022.03.bin
dfu-util -d 0483:df11 -a 0 -s 0x08004000:leave -D cf2-2022.03.bin
```

DFU never touches the nRF51 or the EEPROM (parameters, flight summary).

## 18. Starting a flight

1. **Set up over USB**: battery in, power on, plug USB. `python3
   tools/ahover_usb.py show` (or cfclient on `usb://0`): `image FLIGHT`,
   `state IDLE`, `parameters consistent`. Set the `insp.*` parameters for the
   stage (section 20) with `ahover_usb.py set ...`, then `ahover_usb.py set
   ahover.enable=1` (red blink: USB connected). **Unplug USB.**
2. **Connect the emergency link**: `python3 tools/ahover_ble.py --address
   <ADDR> monitor` on the Mac (or nRF Connect on a phone). Confirm IDLE.
3. **Place the drone**: level, textured floor, **wall on its left, parallel to
   it** (the heading it is placed with is "yaw 0" for the whole flight),
   farther from the wall than the wall's D_FREE (0.85 m with the defaults) and
   closer than 1.9 m. The contract line of `monitor` shows the wall margin the
   core sees. Green 1 Hz blink = ready.
4. **Gesture**: hand (or book) ~10 cm above the drone; after 1 s the green LED
   turns solid; pull it away within 3 s total.
5. **Step back** during the 5 s fast blink; keep a finger on SPACE. Then the
   estimator resets, the final checks run, the drone arms and the core takes
   off.
6. During flight: `l` (BLE land), a clipboard ≤ 0.3 m above the drone (land),
   or SPACE (emergency stop).
7. After landing (green double blink): `python3 tools/ahover_ble.py --address
   <ADDR> log --csv f1.csv` (or plug USB in and use `ahover_download_log.py`;
   do not power off first), then check it (section 9). USB is still needed
   before the next flight, to set `ahover.enable = 1`: the Bluetooth tool
   deliberately does not offer that step. (It is a choice, not a barrier:
   the nRF51 bridges all of CRTP without pairing, so a parameter write fits
   through it like anything else. See the note in section 10.6.)

## 19. Emergency intervention (existing hardware only)

1. **Primary: Bluetooth emergency stop** (`91 03`, SPACE in `monitor`).
   Handled by the firmware supervisor, independent of the app; motors stop in
   ~0.1 s. The drone falls from its current height (up to 0.8 m with the
   default parameters, 0.6 m with the low set of Stage 4), so fly over a soft,
   textured surface.
2. **Bluetooth land** (`l`): controlled descent through the core's LAND mode.
3. **Clipboard above the drone** (< 0.3 m): controlled landing, no electronics
   needed, but it depends on the app and the up sensor.
4. **Supervisor tumble cut-off** (always on): tilted > 60° for 1 s or upside
   down for 0.1 s stops the motors. Last resort: knock it over with a soft
   object (foam board, pillow). Impact (g-force) detection is off by default
   (`supervisor.crashDetectGs = 0`); you may set it (e.g. 4) before flights.
5. **Containment**: this flight needs more room than the hover did, and one
   real wall. The left side must be a flat, hard, matte surface: the contracts
   measure it. (In the milestone-1 log the left sensor, facing a soft barrier,
   read 0.64–0.93 m while the drone held still.) Soft barriers (sheet or net
   over chairs, cushions, cardboard) on the other three sides, at least 0.5 m
   away; textured blanket or rug as floor; ceiling at least the takeoff height
   + 0.5 m above the floor. For Stage 4: about 2.0 m wide (1.5 m to the wall)
   and 1.5 m long.
6. **Built-in bounds** stay active regardless: max 60 s airborne, corridor
   geofence, ceiling, front clearance, battery.

## 20. Staged test procedure

**The procedure itself, with every command, the expected result, the gates
and a record sheet, is [HARDWARE_VALIDATION.md](HARDWARE_VALIDATION.md).**
Summary:

| Stage | Image, propellers | What it shows | Gate |
|---|---|---|---|
| 0 | – | host tests, both images build, flash backed up | all pass |
| 1 | bench, off, USB | the core's margins against a tape measure; validity limits (range, yaw, tilt); data ages; step time | wall within 0.05 m, floor within 0.03 m |
| 2 | bench, off, battery + Bluetooth | the Bluetooth link (full-size packets, range, download identical to USB); then every mode and every safety response with the drone carried by hand (runs a–m) | every run shows the expected modes and reason; setpoints match the mode |
| 3 | flight, off | motors, emergency stop, landing, takeoff timeout | 3/3 stops, 3/3 landings |
| 4 | flight, **on** | first flight: low, 1.0 m standoff, no forward motion, 5 s | expected sequence, no RETREAT/HOVER, no guarantee broken |
| 5 | flight, on | the contract's own distances (0.5 m standoff), no forward motion | three consistent flights, margins ≥ ~0.45 m |
| 6 | flight, on | along the wall: cruise 0.2 → 0.3 → 0.5 m/s | GOVERNED → DONE → landing |
| 7 | flight, on | wind (fan + anemometer): characterisation | – |

**No propellers before Stage 4, and no flight before the bench image (Stages
1–2) and the emergency stop on spinning motors (Stage 3) have passed.** After
every run from Stage 2 on: download the log, check it, plot it.

Feeding back: the measured sensor errors, data ages, tracking errors and the
wind at which the margins start to close go into `insp_default_params()` and
the Webots model in the simulation repository; then copy the core again
(section 2).

## 21. Verification status

Done here, without hardware:

* **The core is the simulation's**: checksums match commit `acf2cb8`; its own
  76 unit-test checks pass on the copy.
* **Platform modules**: 383 checks (gesture, preflight incl. parameter
  consistency, envelope monitor, failsafe lander, clearance hold, range
  statistics, convergence, ring log incl. the parameter block and the
  in-flight read guard, protocol incl. the live record in pieces).
* **Adapter and whole flights**: 370 checks. A model drone (velocity follows
  the setpoint with a lag; the same sensor snapshots, units, publish rates and
  ages as the firmware's) is flown by the real core through the real flight
  cycle (`ahoverHalFlightCycle`, the function the flight task calls). Covered:
  hold and land; fly to the end; the simulation's own 9 m mission; the
  parameter sets of Stages 2, 4 and 6 (`HARDWARE_VALIDATION.md`); A9 refused;
  wall reading lost; driver frozen; short dropout; A6 battery and flow; RETREAT;
  sensed clearance broken; governor guarantee broken; non-finite output;
  operator land; obstacle, end wall, estimator switch; takeoff timeout; landing
  without the ranger; landing backstop.
* **Tools against the C code**: the BLE decoders, the log decoder and
  `insp_check_flight.py` run on packets and log images written by the C tests;
  the checker reaches the onboard verdict on all three sample flights, and
  `insp_plot_flight.py` draws all three (its self-test checks the page against
  the checker's judgements; the pages were looked at in light and dark mode).
* `ahover_usb.py`: argument parsing, log-block packing, the read-back
  comparison and the variable names against the firmware source. **It has
  never been connected to a drone**; the cflib calls match the installed
  cflib 0.1.34.
* **The Bluetooth client against a simulated drone** (`ahover_ble.py
  selftest`; `SimDrone` models the link as read from the nRF51 2022.03 and
  STM32 sources: three characteristics, packets cut on one and segmented on
  the other, one packet down per packet up, a 200-packet queue full of old
  console text, replies dropped when it is full). Covered: skipping the
  backlog; log download byte-identical to the image, also with 5 % of the
  notifications lost and the firmware printing meanwhile, with a wrapped
  ring, on the 20-byte characteristic, and with the automatic fallback to it;
  a log that changes during the download is rejected; records refused in
  flight; live records never assembled from two snapshots, with 10 % loss;
  the emergency stop by both ways in; a keepalive beside a download never
  overlapping a write. Runs under Python 3.9 and 3.15; the Bleak calls match
  the installed Bleak 3.1 API.
* Bench and flight images compile with `-Werror`; the bench image's app
  objects have no reference to `commanderSetSetpoint`.

The model checks wiring, units, timing and every response path. It says
nothing about flight dynamics, and its sensors are ideal apart from 0–2 mm of
jitter.

**Not verified: anything on the drone.** In particular:

* that the firmware's velocity controller follows these setpoints as the
  simulation's PID copy did (gains, the 20° tilt limit, takeoff from the ground
  in velocity mode, the yaw-rate loop);
* touchdown detection with the real ranger near the floor;
* every threshold marked "placeholder" in the simulation (sensor error bounds,
  tilt and yaw limits, speed caps, A6 limits, d_min);
* the cycle duration and stack use on the STM32;
* the Bluetooth path on a real radio: that your Mac receives the "crtpdown"
  notifications (the tool falls back to the milestone-1 characteristic if
  not), the actual packet rate, how long the backlog takes, and the range at
  −16 dBm. The first part of Stage 2 measures each of these.

Stages 1–3 verify the sensing, the timing, the responses and the motor path
before anything flies.
