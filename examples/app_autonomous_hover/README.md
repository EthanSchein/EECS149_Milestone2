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
| Change settings (optional) | USB: `tools/ahover_usb.py set ...` or cfclient (`ahover.*`, `insp.*`) |
| Start a mission | Bluetooth: key `s` in `tools/ahover_ble.py monitor`; the drone decides (section 10.4). After a mission it is ready for the next `s`, in the same connection |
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
                 |  src/inspection/   the InspectionDrone core, see section 2 |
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
implements control logic. The only contract logic outside it monitors the two
contracts the core cannot see, because it never sees their inputs: sensor
accuracy and end-to-end latency (`ahover_contracts.c`, section 4). One
controller, one actuation path.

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
| **Kept** (validated in the hover flights) | Preflight gates, Kalman reset and convergence, arming, sensor acquisition, Bluetooth link and emergency stop, onboard log and USB download, EEPROM summary, LEDs, the bench/flight split, the envelope monitor |
| **Replaced** | The app's TAKEOFF / HOVER / LAND states and the firmware's high-level commander. The core's own modes fly the drone through body-velocity setpoints (`commanderSetSetpoint`) |
| **Removed from the platform**, because a contract now owns them | In-flight battery voltage and flow quality (A6); downward range lost (A2); left-side clearance (the wall channel); the fixed hover altitude band |
| **Added** | `ahover_hal.c` (adapter, response policy, flight cycle), `ahover_contracts.c` (sensor accuracy and latency contracts), the Bluetooth START command and consecutive missions (`ahover_start.c`, replacing the USB `enable` + hand gesture start), `insp.*` parameters and telemetry, log records with the core's view of every step, failsafe lander, `insp_check_flight.py`, `insp_sensor_accuracy.py`, a driver timestamp in `range.c` |

### Files

```
src/
  inspection/            THE CORE, from the simulation, with one change (section 2)
  ahover_hal.c/.h        PURE: adapter between platform and core; the flight cycle
  ahover_contracts.c/.h  PURE: the platform's contracts: sensor accuracy, end-to-end latency
  ahover_safety.c/.h     PURE: preflight checks, envelope monitor, failsafe lander
  ahover_start.c/.h      PURE: whether a Bluetooth START may begin a mission (token, repeats, checks)
  ahover_trigger.c/.h    PURE: up-sensor classifier (cancels the countdown); the former start gesture, unused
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
  inspection/            the simulation's own unit tests of the core (+ the A9 change)
  test_ahover.c          platform modules
  test_hal.c             the adapter, and whole flights of a model drone
  test_flight.c          the real flight task and link task (ahover_flight.c, ahover_link.c) on the host:
                         START over the app channel, consecutive missions, refusals, e-stop, contracts
  stubs/                 host stand-ins for the firmware headers test_flight.c needs
tools/
  ahover_ble.py              Bluetooth LE client (start, status, contracts, live records, console, log download,
                             ranges, diag, land, emergency stop)
  ahover_download_log.py     download the onboard log over USB; decodes it for both tools
  ahover_usb.py              the USB steps from the terminal: show, set parameters, watch
  insp_check_flight.py       check a downloaded flight against the contracts
  insp_plot_flight.py        draw a downloaded flight: modes, contract lanes, margins, velocities (one HTML page)
  insp_sensor_accuracy.py    readings against tape-measured distances: the 10 % accuracy assumption (EA1)
  insp_wind_forces.py        the air's force on the drone over a flight, and the wind that makes it (4.4)
  wind_envelope.py           how much steady wind the airframe can hold, from its thrust (4.4)
HARDWARE_VALIDATION.md       the staged procedure on the drone: commands, expected results, gates, record sheet
```

`ahover_` is the platform's prefix from milestone 1; it no longer means "hover".

## 2. The core

`src/inspection/` is `controllers_shared/c_based/inspection_reallife/` of the
simulation repository (`nilpatel-ucb/crazyflie-inspection-sim`) at commit
`acf2cb8`, with **four changes**:

| Change | Files | Why |
|---|---|---|
| A9's wall threshold is a parameter, `a9_wall_min` = **0.5 m** (the standoff). It was the wall's D_FREE, 0.85 m (standoff + max_rate/alpha + eps). The floor still needs its D_FREE, 0.73 m | `inspection_types_reallife.h`, `inspection_drone_reallife.c/.h`; the core test's refusal case moved from 0.6 m to 0.45 m, plus a check that 0.5 m now starts | the minimum initial clearance requirement was lowered to 0.5 m. 0.5 m is outside the RETREAT margin (0.25 m), so governed flight still starts in GOVERNED, and at the standoff the governor's cap is zero: it never closes in from there |
| The height from which takeoff judges the flow quality (A6) is a parameter, `q_from` = **0.1 m**, as before. `make INSP_FLOW_FROM=0.25` raises it (at most 0.3 m). The battery half of A6 is still judged from 0.1 m | `inspection_types_reallife.h`, `inspection_drone_reallife.c` | the flow sensor is out of focus near the floor: two flights on 2026-12-12 landed at 0.11 and 0.14 m, probably for a low flow quality reading (battery 3.36 V or more). The cost: up to that height the drone climbs without a check that it can see its sideways speed |
| A6 needs `q_steps` consecutive low flow quality readings = **1**, as before. `make INSP_FLOW_LOW_STEPS=5` raises it (at most 5, 0.5 s). The limit, 30, is unchanged | `inspection_types_reallife.h`, `inspection_drone_reallife.c/.h` | with the motors running the quality flickers: flight of 2026-12-12 14:59, above 0.1 m, typically 50 but 4 of 26 readings at 18-24, never two in a row; one of them ended the flight. The cost: a sensor that really is blind lands the drone 0.4 s later |
| The landing keeps its distance from the wall: inside the standoff it moves **away** at `land_wall_gain` = 2 /s × the shortfall, at most 0.3 m/s; never toward the wall, and not on the ground. It was a zero sideways command. A wall reading that jumps away by more than `land_wall_jump` = 0.06 m, or is lost, is replaced by the last distance carried on with the velocity estimate | `inspection_types_reallife.h`, `inspection_drone_reallife.c/.h`; 38 more checks in the core test | flight of 2026-12-12 15:43: the drone slid from 0.41 m to 0.15 m on the way down. The jump rule: in three other flights the reading went from 0.5 m to about 1 m below 0.45 m height, where the wall has a gap. Against a 0.2 m/s push it settles 0.4 m from the wall |

**Make the same changes in the simulation and re-run its runs there**: until
then the code that flies differs from the code that passed in Webots by these
changes. `make -C test` verifies the copy against `src/inspection/CORE.sha256`
and runs the simulation's unit tests (116 checks with the additions) on it.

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
| GOVERNED | takeoff ends with room: ≥ 0.5 m to the wall, ≥ 0.73 m to the floor (A9) | flies forward at `cruise` with both governors active: settles 0.5 m from the wall, 0.5 m above the floor |
| REFUSED | takeoff ends without that room | lands |
| RETREAT | a margin drops to 0.25 m (wall) or 0.23 m (floor) | backs away, still moving forward; back to GOVERNED at 0.4 m |
| HOVER | either margin invalid for more than 3 steps | stops; backs away from a surface last seen inside the standoff; back to GOVERNED when both readings return |
| DONE | `endX` reached | holds position |
| LAND | HOVER for 2 s, floor lost during takeoff, A6, **or the platform asks** | descends at 0.15 m/s, moving away from the wall if it is inside the standoff; motors off for good on touchdown |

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
| 1, 2 | Range sensors: accuracy | A1/A2: reading in range and fresh; tilt ≤ 35°; yaw ≤ 20° (wall). AS: speed along the beam ≤ 1 m/s. **EA1: every valid reading within 10 % of the true distance**; EA2: a flat, matte, continuous target | G1c/G2c: the margin the governor uses rests on readings consistent with 10 % accuracy | A1/A2 **onboard, every step** (core); AS by the envelope; **EA1/EA2 validated experimentally** (4.1). G1c/G2c **onboard, every step** (platform), and rebuilt offline from the log |
| 3 | Margin estimate | – | median of recent readings; invalid when older than 0.2 s | unit tests |
| 5 | Governor (G5) | – | cap, max rate, full rate when far, prev, next | **onboard, every step**, and recomputed offline from the log |
| 6 | Flight response (G6) | wind within rating, battery, flow quality (A6) | moves at the commanded speed within 0.15 m/s | A6 **onboard** with real values. Wind: **contract W** (4.3), on the distance really moved. G6: onboard **proxy** on the Kalman velocity, counted only |
| 9 | Whole drone | room at the start (**A9: ≥ 0.5 m to the wall**, ≥ D_FREE = 0.73 m to the floor), and the above | never within 0.2 m of wall or floor (G9) | A9 and G9 **onboard, on sensed margins**. On the true distance: **not evaluable** onboard |
| L | End-to-end latency | AL1: a driver publishes a measurement within one of its periods of taking it (**experimental**). AL2: a reading is used for at most 2T = 0.2 s (the core's freshness rule) | GL1: acquisition → decision ≤ 50 ms. GL2: publication → decision ≤ 150 ms for every new reading | AL2 **onboard** (core). GL1, GL2 **onboard, every step** (platform). AL1 validated experimentally (4.2) |

As in the simulation, the monitors judge GOVERNED and RETREAT only (the
platform's as well: a step is judged by the mode it started in); takeoff and
landing are outside the contracts and protected by the mode logic, the
platform envelope and the failsafe.

**What cannot be evaluated on the physical drone, onboard or from its log:**

- **Sensor accuracy against the truth (EA1)** and **clearance on the true
  distance (G9)**. The simulator knows the true positions; the drone only
  knows what its sensors say. Onboard, G1c/G2c catch readings that contradict
  each other, not a sensor that is consistently wrong. So the onboard verdict
  `PASS` means *no guarantee broke on sensed data*. The real safety verdict
  needs motion capture, Lighthouse, or a tape measure and a camera,
  timestamp-aligned with the log; `tools/insp_sensor_accuracy.py` judges such
  measurements against the 10 %.
- **The sensors' own measurement delay (AL1)**: the drivers publish a value,
  not the instant it was measured.
- **True tracking error (G6).** The proxy compares the Kalman velocity with the
  setpoint. In the milestone-1 hover log the vertical velocity estimate swung
  ±0.28 m/s around a zero setpoint, against a tolerance of 0.15 m/s: expect
  misses. They are counted (`insp.trkW`, `insp.trkF`), not acted on, as in the
  simulation; use them to fit `track_err`.
- **Wind** (assumption of contract 6). Measured by you and declared (4.3); the
  drone can only contradict it, by its lean.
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
| ASSUMPTION VIOLATED | no guarantee broken, but A9 or A6 failed, a margin was invalid on at least one step under contract, or a reading contradicted 10 % accuracy (an outlier the median rejected: EA1 failed once). The run is excluded, not failed |
| FAIL | G5, sensed G9, G1c/G2c (accuracy) or GL (latency) latched |

Real sensors drop readings, so expect `ASSUMPTION VIOLATED` often; the
simulation's sensors never did. `insp.incW` / `insp.incF` say how many steps,
`insp.accW` / `insp.accF` how many outliers.

### 4.1 Sensor accuracy (contracts 1/2): what is validated by experiment, what is monitored

Requirement: every valid reading r of a surface at true distance d has
|r − d| ≤ 10 % of d (`AHOVER_ACC_REL_ERR`, `src/ahover_config.h`). The drone
never knows d, so the requirement is split into what needs the truth and what
does not:

| | Statement | Established by | If it fails |
|---|---|---|---|
| **EA1** assumption, **experimental** | the requirement itself, on the surfaces flown over | bench: readings at taped distances (HARDWARE_VALIDATION Stage 1.1/1.5, `tools/insp_sensor_accuracy.py`); in flight: the hold distance taped or filmed (Stage 5) | do not fly there: the clearance argument does not apply |
| **EA2** assumption, **experimental** | the target is a flat, matte, continuous surface | the test area (section 19), Stage 1 on that wall | – |
| A1/A2 assumption, runtime | reading in range and fresh, tilt ≤ 35°, yaw ≤ 20° | the core, every step | margin invalid: no closing → HOVER → LAND |
| AS assumption, runtime | speed along the beam ≤ 1 m/s | the envelope's speed limit | LAND |
| **G1c/G2c** guarantee, **runtime** | the margin the governor uses is corroborated by readings that can all be within 10 % | `ahover_contracts.c`, every step under contract; rebuilt offline by `insp_check_flight.py` | latched: this step's output held, LAND, FAIL |

How G1c/G2c is checked. Two readings a and b taken Δt apart that both meet the
requirement satisfy |a − b| ≤ ρ/(1−ρ)·(a + b) + v·Δt + 1 cm (ρ = 0.05; v =
1 m/s from AS; 1 cm for the millimetre values, the attitude estimate and
timing). Each reading the core pushes into its 3-sample median window is
compared so with the median of the window it joins; one that fails is an
**outlier**. A single outlier is what the median is there to reject: it is
counted (`insp.accW` / `accF`) and the flight goes on, but EA1 failed for that
reading, so the run is excluded. When most of the window are outliers the
median is one too, and the governor would act on it: the guarantee is
violated. This step's command, computed from that median, is not sent.

The check is necessary, not sufficient: a sensor that is consistently wrong (a
scale error, a fixed offset) passes it. A model flight in `test_hal.c` reads
15 % long the whole time, raises nothing, and holds 0.43 m from the wall
instead of 0.5 m. Only EA1, measured against the truth, covers that.

Against the absolute error bound eps (0.05 m wall, 0.04 m floor; the core's
default floor eps is 0.03 m, raised by the adapter, `AHOVER_EPS_FLOOR_M`): at
the RETREAT entry margin d_min + eps, where the clearance guarantee is decided,
10 % is 2.8 cm (wall) and 2.7 cm (floor), inside eps; `insp.cfgBits` bit 6
refuses a parameter set where it would not be. At long range (wall beyond
0.5 m, floor beyond 0.4 m) 10 % is the larger of the two.

The bound was 5 % until the bench points of 2026-12-14 (HARDWARE_VALIDATION
1.1 and 1.5): wall 0.11 m at 0.10 m (about 10 % long), floor 0.42 m at 0.39 m
(6 to 9 % long, up to 3.4 cm). Both sensors read long. Two points at
centimetre resolution only: the standard distances still decide EA1.

### 4.2 End-to-end latency (contract L)

Three instants for each channel and step: **publication** (the driver stored
the reading, `rangeGetUpdateTick()`), **acquisition** (the sensor task's
snapshot), **decision** (the core's output for the step that used that
snapshot; the clock is read inside `ahoverHalFlightCycle`, right after
`insp_step`).

| | Statement | Established by | If it fails |
|---|---|---|---|
| **AL1** assumption, **experimental** | a driver publishes a measurement within one of its periods of taking it (Multi-ranger 100 ms, ToF 25 ms) | not observable onboard: the drivers' timing, and an upper bound from a bench step test (Stage 1.6) | the data are older than the error budget assumes |
| AL2 assumption, runtime | a reading is used for at most 2T = 0.2 s after publication | the core's freshness rule, every step | margin invalid → HOVER → LAND |
| **GL1** guarantee, **runtime** | acquisition → decision ≤ 50 ms (`AHOVER_LAT_PIPE_MAX_MS`) | `ahover_contracts.c`, every step under contract (`insp.latMs`, `insp.latMax`) | latched: this step's output held, LAND, FAIL |
| **GL2** guarantee, **runtime** | publication → decision ≤ 150 ms (`AHOVER_LAT_E2E_MAX_MS`) for every reading new at that step | the same (`insp.e2eMaxW` / `e2eMaxF`); offline, a lower bound from the logged data ages | the same |

The bounds. The flight task is woken by the sample and a core step takes well
under 1 ms, so GL1 is nominally a few ms; 50 ms (half a period) absorbs
scheduling jitter and still catches a missed or stalled cycle, which the
failsafe only catches at 350 ms. A reading new at a step was published after
the previous sample, so it is at most one sample period old when acquired:
GL2 = 100 + 50 ms, inside the 0.2 s data age the contracts' error budget
assumes (section 7). A reading that is not new ages under AL2, which the core
already handles gracefully, so GL2 does not judge it. In the model flights the
decision takes no time: GL1 0 ms, GL2 30 ms (wall) and 15 ms (floor).

Why hold and land: a late decision was computed for where the drone was a
while ago, and a closing command is what ages badly; the core's LAND needs
no fresh data: it only ever moves away from the wall. GL1 is the part the app controls and
usually trips first; GL2 is the end-to-end statement the error budget needs.

### 4.3 Wind (contract W)

Taken from the AirSim assurance case
(`examples/contracts/drone_actuation.contract`, at the top of the ScenicProver
artifact), where the simulated drone's wind is drawn per episode and the
corridor property is split into known wind conditions (proved) and unknown
ones (tested):

| AirSim contract | On the drone | Checked by |
|---|---|---|
| assumptions: `windAlong² + windCross² ≤ 6²` (position), `windCross² ≤ 5²`, `windVert² ≤ 2²` (actuation) | **AW**: the same three conditions on the wind **you measured and declared** (`insp.windAlong/Cross/Vert`, `make INSP_WIND_CROSS=…`, or `--wind` afterwards). Ratings **0.5 m/s** each | the numbers: onboard. The wind: an anemometer. Onboard evidence against it: a mean lean above 4° over 1 s |
| `RatedWindActuationAccuracy`: each step the drone closes by its commanded distance, within `track_err` below and `track_err_upper` above the larger of this and the previous command | **G6w**, wall and floor: the same inequality over **1 s** of governed flight, measured by the rangers. At most 0.15 m/s closer than commanded, 0.25 m/s short | onboard (`ahoverWindStep`), and rebuilt offline |
| `VioPositionAccuracy`: position within 0.3 m of the truth | **GP**: the position estimate and the rangers agree within 0.3 m on the distance moved since governed flight began | the same; reported only |
| `CorridorContainmentKnownConds`: inside every rating, never within `d_min` | G9, with AW, A1/A2, EA1 and A6 held: "Containment: kept, inside the known wind conditions" | G9 onboard on sensed margins; the combination in the checker |
| `CorridorContainmentUnknownConds`: the same property outside a rating, tested only | the same line, "OUTSIDE the known wind conditions": nothing is claimed, the flight is one test of it | the checker |
| the proof's condition `MARGIN_BUFFER > EPS + TRACK_ERR_UPPER/ALPHA` | wall 0.30 > 0.05 + 0.15, floor 0.30 > 0.03 + 0.15. Parameters that break it are refused (`insp.cfgBits` bit 7) | onboard, before the start |

Differences, and why:

* **The ratings are not the simulation's.** 6, 5 and 2 m/s belong to a far
  heavier drone. This one has flown in still indoor air only, so nothing above
  0.5 m/s is claimed. Stage 7 (fan and anemometer) is what can raise
  `AHOVER_WIND_RATED_*`; section 4.4 says how far physics lets it go.
* **1 s, not one step.** The rangers do not resolve the movement of one 0.1 s
  step. The per-step inequality, summed, gives the one checked here; it would
  miss an overshoot that reverses within the second.
* **The lean test only sees strong wind**: a steady 4° is about 2.0 to 2.6 m/s
  for this airframe (section 4.4; a model, not yet checked against an
  anemometer). Light wind that was not declared goes unnoticed unless it moves
  the drone.
* **GP is not part of the verdict**: here the margins come from the rangers,
  not from the position estimate. It also grows with the distance flown if the
  takeoff heading is not parallel to the wall.
* **The proof was not redone.** The Lean proof covers the AirSim drone, with
  its constants. Here the structure and the buffer condition are the same, and
  the component guarantees are monitored instead of proved.

Nothing lands because of contract W. AW or G6w not met: verdict `ASSUMPTION
VIOLATED`. Measured in the three flights of 2026-12-12 that reached GOVERNED,
without a fan: lean at most 2.5°; G6w at most 0.07 m/s closer and 0.18 m/s
short; GP at most 0.23 m.

### 4.4 How much wind this drone can take

Two sources: physics from the thrust (`tools/wind_envelope.py`), and the first
flight against a fan (`tools/insp_wind_forces.py`). Neither is a rating: the
ratings still come from fan flights with an anemometer (Stage 7). This says
how far those flights can go, and where to start them.

**Thrust.** Bitcraze publishes no thrust figure. The firmware's own model
(`platform_defaults_cf2.h`, 2.1+ propellers, battery compensation on, the
defaults) gives at most 0.12 N per motor, 0.48 N in all. At 32.5 g (weight
0.319 N) that is a thrust/weight of **1.51**; hovering takes 66 % of full
thrust. The 0.12 N holds only down to about 3.05 V at the motors: at 2.95 V
under load full thrust is 0.43 N (1.36), at 2.8 V 0.39 N (1.21).

**Horizontal wind.** Holding position in a steady wind means leaning until
the side force, weight × tan(lean), equals the drag. Drag is the Crazyflie
2.0's identified rotor drag plus body drag 0.5 ρ CdA v², with CdA not
measured (0.0015 to 0.004 m², nominal 0.0025). The firmware's velocity
controller caps the lean at **20°** (`PID_VEL_ROLL_MAX`), and that, not the
thrust, is the limit:

| Lean | Steady wind held (CdA 0.004 .. 0.0015) | |
|---|---|---|
| 4° | 2.0 .. 2.6 m/s | `AHOVER_WIND_LEAN_MAX_DEG` |
| 10° | 3.7 .. 5.2 m/s (nominal 4.4) | half the limit, the rest for gusts and control |
| 20° | 5.7 .. 8.3 m/s (nominal 6.9) | the firmware limit: the most it can hold |
| 34° | 8.1 .. 12 m/s | thrust limit with 20 % spare: needs another controller |

Flying a command into the wind adds its speed to the airspeed (0.6 m/s
across at most here).

**Downdraft.** Air flowing down through the propellers costs thrust. Between
a fixed-rpm bound (pessimistic) and ideal momentum theory (optimistic), at
full thrust it holds height in 2.1 to 4.1 m/s of downdraft, 1.1 to 2.2 m/s
keeping 20 % of thrust for control; on a 2.95 V battery 0.5 to 1.1 m/s.

**Against the simulation's ratings:**

| AirSim rating | This drone (physics) |
|---|---|
| 6 m/s horizontal (VIO) | about the 20° limit: no margin |
| 5 m/s cross-corridor | near the limit; about 4 m/s leaves room for gusts |
| 2 m/s vertical | at the limit on a full battery; about 1 m/s with margin |
| corridor.scenic's 0 to 9 m/s | beyond about 6 to 7 m/s it cannot hold position |

So, as physics allows at best: about **4 m/s** horizontal and cross,
**1 m/s** vertical. Steady wind only; gusts take more (below).

**The first fan flight** (2026-12-12 17:02, `insp_log_20261212_170406`; fan
about 1.2 m ahead of the drone, blowing against its travel; no wind declared,
not measured):

* **The battery was nearly flat**: 2.9 to 3.0 V under load, against 3.2 to
  3.4 V in the flights before it, and below the firmware's 3.0 V critical
  level. Full thrust was about 0.43 N, not 0.48 N.
* **Horizontally the push was small**: 0.01 to 0.02 N on average, which the
  drag model puts at **1.1 to 2.4 m/s** of airspeed. The drone held its place
  but made no headway for 1.8 s (commanded 0.2 m/s). The 1 s mean lean stayed
  at or below 4° (onboard: 3.6°, so AW passed), in line with the table above.
* **Gusts cost far more lean than steady wind**: the jet's edge tipped the
  drone to 12° within 0.2 s, then −12°. At about 2 m/s, gusts used 60 % of the
  20° limit; the steady figures above are a ceiling, not a rating.
* **Vertically it failed**: it first rose 0.14 m unasked (more lift in the
  moving air), then sank at up to 0.73 m/s for about a second while told to
  climb, to 0.02 m from the floor; RETREAT, then the supervisor locked the
  motors at 2.80 V. With the controller near full thrust, about **0.13 N
  downward** is not accounted for: all the spare thrust at that voltage. Either
  the jet pushed down, or the flat battery gave less than its curve. One flight
  cannot tell them apart; G6w failed (0.64 m/s closer to the floor than
  commanded), so the flight sets no rating.

**Next fan flight**: a full battery (above 3.7 V at takeoff), the same fan
setting, the anemometer reading and the fan's height written down. Logs now
carry the thrust (section 9, version 5), so `insp_wind_forces.py` uses the
thrust the motors actually made and the vertical question has an answer; the
anemometer reading against its wind estimate pins down CdA.

```sh
python3 tools/wind_envelope.py --mass-g 32.5 --vbat 2.95        # the physics, at a battery voltage
python3 tools/insp_wind_forces.py f1.csv --window 20.4:22.2:fan  # a flight: forces and wind, per window
```

## 5. The platform around the core

### State machine

| State | What happens | Exits |
|---|---|---|
| INIT | wait IMU calibration, require Flow deck v2, Multi-ranger, Kalman, PID; initial convergence (non-fatal) | IDLE, or FAULT (≤ 30 s) |
| IDLE | disarmed (external arming reverted, stale external setpoint priority released). Waits for a Bluetooth START (section 10.4), accepted only with the current start token and with every gate check passing. The core runs as a **preview** (below) | PREFLIGHT |
| PREFLIGHT | parameters latched → 5 s countdown → Kalman reset → convergence → final checks → arm → wait `canFly` | FLIGHT; any failure or cancel: disarm → IDLE (a new `s` is needed) |
| FLIGHT | **the core is in control.** Each cycle: envelope check → core step → responses → setpoint | TOUCHDOWN, FAULT |
| TOUCHDOWN | motors off; null setpoints until the supervisor reports not flying; disarm; hand the commander back | DONE, FAULT |
| DONE | disarmed, verdict published; once the log is frozen (2 s), the mission's state is reset (below), **no automatic repeat** | IDLE, by itself |
| FAULT | latched until reboot; the app sends no flight commands | – |

**Preview.** Outside a flight the same core runs on the live sensors with its
output discarded (`insp.flags` bit 7, `insp.mode` 255). `insp.wallM`,
`insp.floorM`, their validity bits and `insp.wallAge` / `insp.floorAge` are the
real, filtered values, so the sensing can be checked on the bench and the
drone positioned before a flight. The results of the last flight
(`insp.monW`, `insp.incW`, `insp.verdict`, ...) are not overwritten by it.

**Consecutive missions.** On leaving DONE the flight task resets everything that
belongs to one mission: flight-state variables and timers, the core's step
state, the envelope monitor, the accuracy and latency contract monitors, the
failsafe watchdog, the convergence tracker, the preflight phase and the per-flight
reports. Then it enters IDLE with a **new start token**, so a START read from
the previous mission's status cannot start the next one. The next mission
needs a new `s`, and passes the same gate and the same preflight sequence as
the first. Nothing else carries over except the parameters (they are
latched again at the next start) and the EEPROM summary (it holds the latest
mission). FAULT is still latched until a reboot. The onboard log holds one
mission: the next START overwrites it (download it first: `d` in `monitor`).

### Preflight checks (`src/ahover_config.h`)

Gate (before a START is accepted): IMU calibrated, both decks, Kalman,
PID, fresh sensor data, finite estimate, **USB unplugged** (flight image),
battery ≥ 3.80 V and not low, level (≤ 5°), on the ground (down range
≤ 0.15 m), front/back/left/right clear ≥ 0.30 m **with hold**, supervisor can
arm and is not tumbled/locked/crashed, **no external setpoint source active**,
**inspection parameters consistent** (`insp.cfgBits = 0`, section 8).

Final (after the Kalman reset): all of the above + up clearance ≥ takeoff
height + 0.5 m + estimate at origin (|x|,|y| ≤ 0.1 m, z ∈ [−0.1, 0.15] m) +
converged (spread of `kalman.varPX/PY/PZ` < 0.001 over 20 samples spanning
≥ 1.9 s, the criterion of cflib) + height variance `kalman.varZ` ≤ 0.01 m².

The filter is reset once per mission, and this is checked: `kalman.nReset` must
move within 1 s, and any further reset restarts the window (or, once
converged, aborts the start). **PX and PY only converge if the filter fuses
optical flow**: the flow driver drops every frame in which the sensor reports
no motion (`motion.motion` ≠ `0xB0`), and without flow their variance grows
without bound, however long one waits (`test/test_kalman.c`). Height converges
regardless, from the ToF. While waiting, the console shows every 2 s the
variances, the spreads, the window and the number of flow and ToF
measurements fused; a failure adds a line `NOT CONVERGED: <cause>` and the
whole window. The same figures are in the log group `ahover` (`cvPX`, `cvPY`,
`cvPZ`, `cvCount`, `cvMs`, `cvFlow`, `cvTof`, `cvExtra`). `monitor` saves all
console text to `insp_console_<time>.txt`.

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
| **G1c/G2c** latched (most of a median window inconsistent with 10 % accuracy) | platform monitor → adapter | this step's setpoint is replaced by a zero-velocity hold, then LAND: the command came from a median that is itself an outlier. Verdict FAIL. (If G9 has latched too, its rule wins: backing away is safe whatever the readings) |
| Single accuracy outlier | platform monitor | counted (`insp.accW/accF`); the median rejects it. Verdict ASSUMPTION VIOLATED |
| **GL** latched (acquisition → decision > 50 ms, or a new reading > 150 ms old at the decision) | platform monitor → adapter | zero-velocity hold for this step, then LAND. Verdict FAIL |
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
| A6 thresholds are instantaneous | core | Hover log: battery 3.57–3.70 V under load (limit 3.2 V); flow quality 74–153 at 0.3 m but 34–53 in the first 5 cm (limit 30; not judged below 0.1 m, or `INSP_FLOW_FROM`). A single low sample lands the drone (flow quality: `INSP_FLOW_LOW_STEPS` in a row). Watch both on your floor before lowering anything |
| RAM | 6.7 kB spare of 128 kB, CCM 0.5 kB of 64 kB | The log holds 350 records = 35 s; older records are overwritten |
| Bluetooth is slow and poll-driven | The drone sends one packet for each packet it receives, at most ~31 bytes, 15–30 times a second (section 10.1) | Enough to watch a flight (a few records a second) and to fetch the log afterwards (about half a minute). Not a replacement for the onboard log: only that has every step |
| Bluetooth range is short | The nRF51 transmits at −16 dBm (`ble.c`) | A few metres. Keep the Mac near the flight; at the far end of a long wall the link, **and with it the emergency stop**, may be gone. The flight itself does not notice |

## 8. Parameters

Set over USB (`tools/ahover_usb.py set group.name=value`, or cfclient) before the flight; latched (and clamped) when a
START is accepted, again for every mission; reset on reboot.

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
| `windAlong`, `windCross`, `windVert` | 0 | ±20 | the wind you measured, m/s; cross + toward the wall (4.3) |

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
| 1 | A9's wall threshold (0.5 m) not above the RETREAT entry margin (`wDMin + 0.05`), or it or the standoff (`wDMin + wBuf`, + 0.05 + 0.05) beyond the 1.9 m the wall sensor is trusted to |
| 2, 3 | wall / floor buffer below twice the sensor error: RETREAT would start at the standoff |
| 4 | the RETREAT exit margin is not above both RETREAT entry margins. There is **one** exit margin for both channels: `min(0.4, d_min + ⅔ buffer)` over the two. Lowering one standoff a lot while the other keeps its `d_min` trips this |
| 5 | the core's step period is not the platform's 100 ms |
| 6 | the 10 % sensor accuracy is coarser than eps at a RETREAT entry margin (`fDMin` above 0.32 m, `wDMin` above 0.40 m) |

### Group `ahover` (platform)

| Param | Default | Meaning |
|---|---|---|
| `land` | 0 | 1 = land now / cancel preflight (self-clearing); same as BLE LAND |
| `vbatTakeoff` | 3.8 | minimum resting voltage to start, V |
| `clearHoriz` | 0.3 | side clearance m (section 5) |
| `geofence` | 1.5 | sideways corridor limit m (0.2–3.0) |
| `varZMax` | 0.01 | m², height-variance limit (0.0001–0.25) |
| `flightBuild` | – | read-only: 1 flight image, 0 bench image |
| `testStall` | 0 | bench images only: 1 = stall the flight task 1 s during a dry run (failsafe test) |
| `horizDiag` | 1 | bench images only (section 5) |
| `restAid` | 1 | between the preflight reset and arming, a drone at rest on the floor (motors off, level, down range ≤ 80 mm, raw gyro ≤ 3 deg/s) is reported to the Kalman filter as not moving, because the flow sensor is out of focus there. The convergence criterion is unchanged, but it no longer shows that the flow sensor can see the floor: the console warns if `squal` is below `insp.qMin`, and A6 lands the drone if it still is above 0.1 m (`INSP_FLOW_FROM`). 0 = optical flow only |

## 9. Telemetry

### Log groups (cfclient over USB, on the ground)

`insp` — the core's view of the latest step:
`mode` (0 TAKEOFF, 1 GOVERNED, 2 HOVER, 3 RETREAT, 4 LAND, 5 DONE, 6 REFUSED,
255 not flying), `flags` (bit 0 wall valid, 1 floor valid, 2 A9 checked, 3 A9
ok, 4 A6 violated, 5 motors off, 6 landing requested by the platform, 7
preview), `wallM`, `floorM`, `wallCmd`, `floorCmd`, `vx`, `vy`, `vz` (setpoint
sent), `x`, `monW`, `monF` (1 = violated, latched: bit 0 cap, 1 rate, 2 full,
3 prev, 4 next, 5 clearance, 6 accuracy, 7 latency), `verdict` (0 none, 1
PASS, 2 INCOMPLETE, 3 ASSUMPTION VIOLATED, 4 FAIL), `cfgBits`, `incW`, `incF`,
`trkW`, `trkF`, `retreats`, `hovers`, `stepUs`, `stepUsMax` (duration of a
cycle, µs), `wallAge`, `floorAge` (ms), `minWall`, `minFloor` (smallest sensed
margin under contract, −1 = none), `accW`, `accF` (accuracy outliers),
`latMs` (acquisition → decision of the latest step, ms; also on the ground),
`latMax`, `e2eMaxW`, `e2eMaxF` (largest GL1 / GL2 values under contract this
flight, ms), `windBits` (contract W, 1 = not met: 0 declared wind above a
rating, 1 lean, 2 wall movement, 3 floor movement, 4 position estimate).

`ahover` — platform status: `state`, `reason`, `pfPhase`, `startTok` (start
token, section 10.4), `startReady` (1 = IDLE and every gate check passes), `pfFailed`
(failing `AHOVER_PF_*` bits, `ahover_safety.h`), `rangeValid`, `samples`,
`snapAge`, `recCount`, `airMs`, `flags`, `pfAdvisory`, `horizRaw`, `horizHeld`.
Reason codes: `AHOVER_REASON_LIST` in `src/ahover_types.h` (0-based).

`ahvLast` — last session, from EEPROM: `valid`, `state`, `reason`,
`flightBuild`, `flights`, `records`, `airMs`, `maxZ`, `minVbat`, `maxDrift`,
`maxTilt`, `verdict`, `mode`, `minWall`, `minFloor`.

### Onboard log

A session starts when a START is accepted and is frozen 2 s after DONE,
FAULT or an aborted preflight. **One 72-byte record per core step** (10 Hz):
time, state, reason; the six ranges; flow quality; position, velocity,
attitude; battery; the core's view of that step: mode, flags, both margins,
both governor commands, the setpoint sent, the monitor bits (the core's and
the platform's) and the age of the wall and floor readings; and the
**thrust**: the controller's command and the four motors' duty cycles. The
**parameter set the flight used** is stored with it, including A9's wall
threshold and the accuracy, latency and wind bounds (log version 5; the tools
still read versions 2 to 4, whose 60-byte records have no thrust, and judge
them by the contracts their firmware had). 330 records = 33 s; when full the
oldest are overwritten.

The thrust columns of the CSV, blank in older logs:

| Column | Meaning |
|---|---|
| `thrust_cmd`, `thrust_cmd_n` | the controller's collective command (`stabilizer.thrust`), raw 0–65535 and in N: raw / 65535 × 4 × 0.12 N |
| `m1_pwm` … `m4_pwm` | each motor's duty cycle, 0–1 (`motor.m1`…`m4`) |
| `thrust_est_n` | the thrust the motors made, N: the firmware's thrust curve for the 2.1+ propellers at duty × battery voltage |
| `motors_saturated` | motors that asked for more than full duty (`motor.mNreq` > 65535): the thrust asked for was not there, from a flat battery or the cap that keeps attitude control |

`thrust_est_n` below `thrust_cmd_n` means the battery could not deliver. Both
assume the firmware's defaults (battery compensation on, 2.1+ propellers). The
thrust is only logged: the app decides nothing on it, and a firmware without
one of these variables still flies, with those columns blank.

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
same 72 bytes that go into the log, decoded by the same code, so the columns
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
with what the onboard monitors latched; the accuracy guarantee G1c/G2c
**rebuilt** from the raw readings, their ages and the attitude (the core's
median window step by step) and compared likewise; the latency verdict and the
age of every new reading; the G6 proxy statistics; whether every setpoint is
what its mode says (or the hold of a contract response); and the data ages. It ends with the verdict on
sensed data and a reminder of what needs an external measurement. The CSV uses
the simulation's column names (`mode`, `wall_margin`, `wall_cmd`, `vy_out`, …)
where the meaning is the same.

`insp_plot_flight.py` draws the same log as one self-contained page
(`f1.html`, no network, no extra Python packages): the controller mode over
time; one lane per contract (A9, A1, A2, A6, G5, G9, G1c/G2c per channel, GL, G6), thin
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
python3 tools/ahover_usb.py watch --csv bench.csv        # the core's view, 10 Hz (Stage 1)
```

The same things cfclient does on `usb://0`, without cfclient: parameters are
set and read back, the consistency check (`insp.cfgBits`) is shown in words,
and `watch` prints the log group `insp` beside attitude, battery and flow
quality. Missions are not started over USB: unplug, then `s` over Bluetooth.

### LEDs

Front-right **green** = status, front-left **red** = warning.

| Pattern | Meaning |
|---|---|
| green 1 Hz | idle, every start check passes: `s` would start a mission |
| red 1 Hz | idle, a gate check fails (`ahover.pfFailed`): `s` is refused |
| green fast blink | countdown / preflight: step back |
| green solid | flying, contracts in force or normal landing |
| green + red solid | RETREAT or HOVER, or a landing for a safety reason |
| green double blink | done, landed, disarmed (≈ 2 s, then back to idle) |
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
| **Start a mission** | `D2 41 08 <token> <nonce>`, then poll | this app: the flight task decides (section 10.4). Reply `D2 41 88 nonce result state token failed(4)`. Repeat until answered: a repeat of the same token and nonce gets the first answer and does nothing else |
| Status request | `D2 41 01`, then poll with `FF` | this app (19-byte reply, `ahover_proto.h`) |
| Ranges request | `D2 41 03`, then poll | this app: six distances, validity, blocked masks |
| Sensor statistics | `D2 41 04 <0..5>` / reset `D2 41 05` | this app: per-sensor counters (every sample) |
| Contract status | `D2 41 06`, then poll | this app: core mode, margins, governor commands, monitor verdicts (`ahoverInspMsg_t`) |
| Latest log record | `D2 41 07 <offset> <len>`, then poll | this app: the newest 72-byte record in pieces of ≤ 26 bytes. Offset 0 takes a snapshot; each reply names its snapshot and offset, so pieces are never mixed |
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
python3 tools/ahover_ble.py --address <ADDR> monitor          # s = start, SPACE = e-stop, l = land, d = log, q = quit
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

**Starting missions (`s` in `monitor`).** Connect, wait for the status line,
check it shows `READY: press s` (green 1 Hz), stand back, press `s`. The tool
sends START with the start token of the status on screen and a new nonce, and
prints the drone's answer:

| Answer | Meaning |
|---|---|
| `START accepted: preflight countdown started` | the usual 5 s countdown (`l` or a hand above the drone cancels), Kalman reset, convergence, final checks, arming |
| `refused: a preflight check fails: USB,BATTERY` | the gate checks of that cycle, by name; nothing happens |
| `refused: the drone is not waiting for a start (it is in PREFLIGHT)` | only IDLE accepts a start: not INIT, PREFLIGHT, FLIGHT, TOUCHDOWN, DONE or FAULT |
| `refused: the drone's status changed since it was read; press s again` | the token did not match: the drone re-entered IDLE (after a mission, an abort or a reboot) after the status on screen was read |
| `refused: the request was too old ...` | the flight task got to it more than 0.5 s after it arrived: never acted on late |
| `no decision ...` / `no answer` | look at the status line before pressing again |

The drone decides alone, at its next 100 ms cycle, with that cycle's checks;
the tool only asks. After a mission the drone shows DONE for about 2 s (log
frozen, verdict on the console), resets the mission's state and returns to
IDLE with a new token: press `s` again for the next mission, in the same
connection. `d` downloads the finished mission's log in the same connection
(IDLE, DONE or FAULT only) to `insp_log_<time>.csv`/`.json`: do it before the
next `s`, which overwrites the onboard log. There is deliberately no `start`
command outside `monitor`: a mission can only be started with the emergency
stop on the SPACE bar.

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
| Status / contract / live polling, LAND, START | handled by AHV-LINK at priority 1, below the flight and sensor tasks (2) and the stabilizer (5); replies are queued without waiting and dropped if there is no room | – |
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
emergency stop, **start a mission** (it can read the start token like any
client; the drone still refuses unless it is in IDLE with every check passing,
and runs the full countdown), or crash the firmware (for example, `mem.c` ASSERTs, which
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
  they share with it is held for a single 72-byte copy.
* Losing BLE (range, Mac asleep) has no effect on the flight, once started.
  Neither has using it: no setpoint, parameter or contract input can arrive
  that way. A client can ask for three things: start (only from IDLE, with
  every gate check passing; the drone decides), land and (through the
  firmware supervisor) stop.

## 12. Timing and bounded execution times

| Item | Value |
|---|---|
| Core step period T | 100 ms: one sensor sample (`vTaskDelayUntil`), one cycle of the flight task, woken by the sample |
| Cycle duration | to be measured on the drone: `insp.stepUsMax` (Stage 1). The core is ~3 kB of code with no loops over data; expect well under 1 ms |
| Setpoint in force | from one step to the next; the firmware's PIDs run at 100 / 500 Hz in between |
| Data age at the step | wall: 0–100 ms since the driver published it, plus the measurement's own age; floor: 0–25 ms |
| Acquisition → decision (GL1) | a few ms nominal (`insp.latMs`); contract bound 50 ms |
| Publication → decision of a new reading (GL2) | wall ≤ ~105 ms, floor ≤ ~30 ms nominal; contract bound 150 ms |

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

## 13. Starting and landing: accidental activation and failure

| Scenario | Outcome |
|---|---|
| `s` pressed with a check failing (USB, battery, tilt, held up, obstacle, external setpoints, parameters, ...) | refused, failing checks named; nothing happens |
| `s` pressed twice, or the request repeated by the tool on a lossy link | one mission: a repeat (same token and nonce) gets the first answer; a second press after acceptance is refused (not IDLE) |
| `s` from a status read before the drone re-entered IDLE (previous mission, abort, reboot) | refused (token) |
| START that reaches the flight task late (> 0.5 s) | refused (expired), never acted on |
| `s` while a mission is running, landing, or in DONE / FAULT | refused (state) |
| Operator leans over during the 5 s countdown | cancel (≥ 0.2 s covered) → IDLE; a new `s` is needed |
| Drone picked up or placed by hand | gate fails (not level / not on ground): refused |
| USB still plugged in (flight image) | gate fails: refused |
| Link lost after `s` | the mission runs on its own (as before); `l`/SPACE unavailable until reconnected; a hand above the drone still lands it |
| Up sensor dead (always "no target") | the countdown cannot be cancelled by hand, and in flight the hand-land would be unavailable → use `l` / SPACE |
| Up sensor stuck "close" | a start is cancelled in the countdown; the final check requires up clearance before arming |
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
| Dead up sensor | – ("no target" reads as clear) | no hand cancel / hand land: use `l` / SPACE |
| Poor flow texture | core (A6), `squal` < 30 once above 0.1 m (`INSP_FLOW_FROM`) | LAND |
| Low battery | < 3.8 V resting: no start. In flight: core (A6) < 3.2 V; power manager low | LAND |
| Sensor task stalled | the flight task runs on the old snapshot: GL1 (> 50 ms) under contract; snapshot > 0.5 s old; the core sees the readings go stale | hold, LAND |
| Flight task late (50–350 ms) | GL1, under contract | hold, LAND |
| Flight task stalled | failsafe in the sensor task | failsafe landing |
| A range reading far off (reflection, multipath, the wrong target) | G1c/G2c | once: counted, the median rejects it. Twice in a window: hold, LAND |
| A range sensor consistently wrong (bias, scale) | **not detectable onboard** | EA1, validated against a tape (Stage 1, 5) |
| Both app tasks stalled | supervisor: setpoint older than 2 s | motors off, locked. Also: BLE emergency stop, tumble cut-off |
| Drift along or away from the wall | corridor geofence, speed 1 m/s, front/back/right clearance | LAND |
| Drift toward the wall | wall channel | governor, RETREAT |
| Climbing away | ceiling | LAND |
| Estimate NaN / jump / large height variance / mismatch with ToF | envelope monitor | LAND |
| Kalman reset by the firmware's own out-of-bounds supervisor | jump + variance checks | LAND |
| Estimator or controller switched | status check | LAND |
| External setpoints | commander priority | on the ground: start blocked. In flight: outranked |
| Tumble / emergency stop | supervisor (motors already off) | FAULT |
| Firmware assert | `assertFail()` stops motors and reboots | after reboot: stays idle until a new START with the new boot's token |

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
make -j8 AHOVER_FLIGHT=1 INSP_CRUISE=0.2 INSP_END_X=2.0 INSP_MISSION_S=25 INSP_WALL=1.5   # 2 m along the corridor, 1.5 m from the wall
# INSP_NO_BATTERY=1 added: testing only, the app ignores the battery (no start minimum, no A6 voltage limit, no low-battery landing)
# Flown on 2026-12-12 (1.5 m at 0.5 m from the wall, verdict PASS on sensed data):
#   INSP_CRUISE=0.2 INSP_END_X=1.5 INSP_MISSION_S=25 INSP_WALL=0.5 INSP_FLOW_FROM=0.25 INSP_FLOW_LOW_STEPS=5 INSP_NO_BATTERY=1
# Seen in that flight: the battery fell to 2.71 V (charge it, leave INSP_NO_BATTERY out), and while holding position and
# landing the drone slid about 0.35 m toward the wall, touching down 0.15 m from it. The landing has since been changed
# to keep its distance (section 2); that change has not flown yet.
# INSP_WIND_ALONG=, INSP_WIND_CROSS=, INSP_WIND_VERT= : the wind measured at the flight line, m/s (section 4.3)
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

1. **Parameters, if the stage needs any** (section 20): battery in, power on,
   plug USB. `python3 tools/ahover_usb.py show` (or cfclient on `usb://0`):
   `image FLIGHT`, `state IDLE`, `parameters consistent`; then
   `ahover_usb.py set ...`. **Unplug USB** (a flight image refuses to start
   while USB power is present). With the default parameters skip this step.
2. **Connect**: `python3 tools/ahover_ble.py --address <ADDR> monitor` on the
   Mac. Confirm the status line shows IDLE.
3. **Place the drone**: level, textured floor, **wall on its left, parallel to
   it** (the heading it is placed with is "yaw 0" for the whole flight),
   at least 0.5 m from the wall (A9; leave a few cm for drift during the
   climb) and closer than 1.9 m. The contract line of `monitor` shows the wall margin the
   core sees. Ready = green 1 Hz blink and `READY: press s` on the status
   line; otherwise the failing checks are named there.
4. **Start**: step back, keep a finger near SPACE, press `s`. The tool prints
   the drone's answer (section 10.4); a refusal names its reason.
5. **Stay back** during the 5 s fast blink (`l`, or a hand above the drone,
   cancels). Then the estimator resets, the final checks run, the drone arms
   and the core takes off.
6. During flight: `l` (BLE land), a clipboard ≤ 0.3 m above the drone (land),
   or SPACE (emergency stop).
7. After landing (green double blink, then IDLE after about 2 s): press `d`
   to save the log (`insp_log_<time>.csv`), then check it (section 9). The
   next `s` starts the next mission, in the same connection; it overwrites
   the onboard log. (Without `monitor`: quit, `ahover_ble.py log --csv f1.csv`,
   or USB and `ahover_download_log.py`; do not power off first.) To change
   parameters between missions: quit `monitor`, plug USB, `ahover_usb.py set`,
   unplug, reconnect.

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
| 1 | bench, off, USB | the core's margins against a tape measure (EA1); validity limits (range, yaw, tilt); data ages, latency, step time | every reading within 10 % of the tape (`insp_sensor_accuracy.py`); latency within its bounds |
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
the Webots model in the simulation repository, together with the A9 change
(section 2); then copy the core again.

## 21. Verification status

Done here, without hardware:

* **The core is the simulation's plus the four changes** (section 2): checksums
  match `CORE.sha256`; the simulation's unit tests, with the additions,
  pass on the copy (116 checks).
* **Platform modules**: 559 checks (gesture, the START decision (token,
  repeats, state, checks, age, token sequence), preflight incl. parameter
  consistency, envelope monitor, failsafe lander, clearance hold, range
  statistics, convergence, ring log incl. the parameter block and the
  in-flight read guard, protocol incl. the live record in pieces; the
  accuracy monitor driven through the core's own median window: spikes,
  lasting errors, alternating outliers, physical fast approaches, the card
  of bench run 2n, gaps,
  judged and not; the latency monitor: bounds, new vs held readings, clock
  wrap).
* **Adapter and whole flights**: 727 checks. A model drone (velocity follows
  the setpoint with a lag; the same sensor snapshots, units, publish rates and
  ages as the firmware's) is flown by the real core through the real flight
  cycle (`ahoverHalFlightCycle`, the function the flight task calls). Covered:
  hold and land; fly to the end; the simulation's own 9 m mission; the
  parameter sets of Stages 2, 4 and 6 (`HARDWARE_VALIDATION.md`); A9 refused
  at 0.4 m and accepted at 0.6 m; wall reading lost; driver frozen; short
  dropout; A6 battery and flow; RETREAT; sensed clearance broken; governor
  guarantee broken; non-finite output; a single wall outlier (counted, flight
  goes on), a lasting wall or floor error (held, landed), a consistent 15 %
  error (not detectable); a decision 80 ms late (held, landed), 40 ms late
  (within), late during takeoff (not judged); operator land; obstacle, end
  wall, estimator switch; takeoff timeout; landing without the ranger; landing
  backstop; landing pushed toward the wall at 0.2 m/s, with and without a gap
  low in the wall, and with the flow sensor blind to it; wind: still air, a
  side push, a lean, declared inside and above the rating. Every nominal flight also checks that no accuracy or latency
  monitor fires.
* **The real flight and link tasks** (`test_flight.c`, 670 checks, and
  86 with the options `INSP_FLOW_FROM=0.25 INSP_FLOW_LOW_STEPS=5
  INSP_NO_BATTERY=1`):
  `ahover_flight.c` and `ahover_link.c`, unchanged, compiled as a flight image
  on the host against stand-ins for FreeRTOS, the supervisor, the commander,
  the sensors and the app channel; a model drone flies; START and LAND reach
  the drone as app-channel packets. Covered: boot to IDLE and READY; START
  accepted and the full preflight sequence; START refused for USB, battery,
  tilt, obstacle, held up, external setpoints, tumble, inconsistent
  parameters and two at once (nothing happens, the drone stays in IDLE);
  refused for a wrong or stale token, in PREFLIGHT, FLIGHT, TOUCHDOWN, DONE
  and FAULT, as a repeat of
  an accepted press (no second mission), and when the flight task is late
  (PENDING, then EXPIRED, never acted on late); three and more missions in a
  row with every mission variable, timer and monitor checked back at its
  initial value in IDLE, and a log per mission; a contract violation
  (accuracy: held, landed) followed by a clean mission, an A9 refusal (0.4 m)
  followed by a clean mission; countdown cancelled over Bluetooth and by
  hand, operator land in flight; the failsafe after a stalled flight task,
  then a normal mission; the emergency stop (`91 03`) in flight after a
  mission (motors off, FAULT, every later START refused: state), and in IDLE
  and in the countdown (start aborted, every later START refused: the
  SUPERVISOR check; nothing arms). 16 missions in all, no restart, one link.
  The estimator: no flow (not converged, cause and window on the console, no
  arming, then a clean mission), task jitter, an unrequested reset while
  converging and after arming, a reset that is not carried out.
* **The firmware's real Kalman filter** (`test_kalman.c`, 21 checks; needs the
  CMSIS submodule, else skipped): at rest on the floor the criterion is met in
  2.2 s with 100 or 10 flow frames per second, never with none or one every
  2 s, and never without the ToF.
* **Tools against the C code**: the BLE decoders, the log decoder and
  `insp_check_flight.py` run on packets and log images written by the C tests;
  the checker reaches the onboard verdict on all six sample flights (pass, wind,
  clearance, lost reading, accuracy, latency; its rebuilt accuracy check
  agrees with the onboard monitor) and on version 2 and 3 logs, and
  `insp_plot_flight.py` draws them (its self-test checks the page against
  the checker's judgements; the pages were looked at in light and dark mode
  before the accuracy and latency lanes were added).
  `insp_sensor_accuracy.py`: the 10 % judgement, the CSV formats, time windows.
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
  flight; live records never assembled from two snapshots, with 5 % loss;
  START: the result names read from `ahover_start.h`, the C-encoded replies,
  accepted with lost answers (repeated, one mission), refused for checks,
  token and state, PENDING answers waited out, never decided; `monitor`'s
  keys driven once on a pseudo-terminal against the simulated drone (s, d,
  SPACE; not part of `make`);
  the emergency stop by both ways in; a keepalive beside a download never
  overlapping a write. Runs under Python 3.9 and 3.15; the Bleak calls match
  the installed Bleak 3.1 API.
* Bench and flight images compile with `-Werror`; the bench image's app
  objects have no reference to `commanderSetSetpoint`. After the A9, accuracy
  and latency changes every app source (and the changed core files) was
  compiled again for the STM32 with the firmware's own flags, bench and
  flight, without a warning; the images were not relinked here (`make -j8`
  rebuilds them).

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
* that the sensors meet 10 % on your wall and floor (EA1), and the drivers'
  own measurement delay (AL1): Stage 1;
* the latency bounds against the real scheduler (`insp.latMs` on the bench,
  `insp.latMax` after each flight);
* the cycle duration and stack use on the STM32;
* the Bluetooth path on a real radio: that your Mac receives the "crtpdown"
  notifications (the tool falls back to the milestone-1 characteristic if
  not), the actual packet rate, how long the backlog takes, and the range at
  −16 dBm. The first part of Stage 2 measures each of these.

Stages 1–3 verify the sensing, the timing, the responses and the motor path
before anything flies.
