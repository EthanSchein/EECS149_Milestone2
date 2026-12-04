# Autonomous hover app (EECS 149, milestone 1)

Onboard Crazyflie 2.1 app: wait for a radio-free start gesture, take off to a
configurable height (default **0.3 m**), hover 10 s while logging all sensors at
10 Hz, land, disarm and stay idle. Everything runs on the STM32; no radio or USB
link is needed during flight.

Hardware: Crazyflie 2.1 (brushed), Flow deck v2, Multi-ranger deck, a Mac with
Bluetooth LE. **No Crazyradio and no debug probe are needed for anything:**

| Task | How |
|---|---|
| Flash / restore firmware | USB DFU (STM32 ROM bootloader), section 12 |
| Allow a flight, change settings | USB + cfclient parameters (`ahover.*`) |
| Start | hand gesture over the Multi-ranger's up sensor |
| Flight | fully onboard (Kalman + PID + high-level commander) |
| Live status, remote land, **emergency stop** | Bluetooth LE from the Mac (`tools/ahover_ble.py`) or a phone (nRF Connect) |
| Flight data | onboard RAM log over USB after landing, plus an EEPROM summary |
| nRF51 firmware update | not possible without a radio or probe, and not needed |

Built against this repository at `2026.08-107-g2231bbfe`.

> **Two images.** `make` builds a **bench** image that cannot fly (it never
> calls the high-level commander and reverts any arming). `make AHOVER_FLIGHT=1`
> builds the **flight** image. The output file name says which one it is.

---

## 1. Relevant firmware architecture

```
                         stabilizer task, 1 kHz (src/modules/src/stabilizer.c)
 IMU ─┐                 ┌───────────────────────────────────────────────────────┐
 Flow deck (PMW3901) ───┤ Kalman estimator ──> state (pos, vel, attitude)        │
 Flow deck ToF (VL53L1)─┘        │                                               │
                                 v                                               │
 high-level commander ──> setpoint ──> supervisor (may override) ──> PID ──> motors
 (planner: takeoff/land)   ^ priority      ^ tumble/e-stop/watchdog   only if    │
          ^                │ CRTP > HL     │                          allowed    │
          │                │               └──────────────────────────────────────┘
          │       CRTP setpoints from any client (USB/BLE) override the HL commander
          │
   this app (App Layer, 3 FreeRTOS tasks)
     AHV-SENS 10 Hz : reads log variables -> snapshot, onboard log, watchdog
     AHV-FLT  20 Hz : state machine + safety checks -> arm / takeoff / land
     AHV-LINK       : app-channel commands (STATUS, LAND) over BLE or USB

 Mac/phone ──BLE──> nRF51 ──syslink (UART)──> STM32 radiolink ──> CRTP
```

* **App layer** (`app_handler.c`, `docs/userguides/app_layer.md`): `appInit()`
  is called from `systemInit()`. This app overrides the weak default because it
  must register a memory handler before the memory subsystem's CRTP task starts
  (later registration hits an `ASSERT`). It creates its own tasks.
* **Out-of-tree build** (`tools/make/oot.mk`): the whole firmware plus this
  directory is built into `./build`; `app-config` is merged into `build/.config`.
  Out-of-tree apps cannot add Kconfig symbols, so tunables are defines in
  `src/ahover_config.h`, make variables and runtime params.
* **Estimator**: the Flow deck forces the Kalman filter. It fuses IMU, flow and
  downward ToF. x/y are dead-reckoned from flow (slow drift); z is observed.
* **Controller**: auto-select resolves to PID.
* **High-level commander** (`crtp_commander_high_level.c`, `planner.c`): plans
  trajectories and produces setpoints onboard at 100 Hz, far inside the
  supervisor's 0.5 s commander watchdog, so **no external keepalive is needed**.
  A landing trajectory ends in planner state IDLE, which emits a null setpoint:
  the motors stop at touchdown by themselves. `plan_land()` is also accepted on
  the ground, so the app only lands from TAKEOFF/HOVER.
* **Commander priorities** (`commander.c`): any streamed CRTP setpoint has a
  higher priority than the HL commander, **stops the planner** and keeps control
  until a client relaxes the priority. See section 4.6.
* **Supervisor** (`supervisor.c`): arming, tumble detection, emergency stop,
  commander watchdog, preflight and landing timeouts. The brushed CF2.1 auto-arms
  by default; `app-config` sets `CONFIG_MOTORS_REQUIRE_ARMING=y` and
  `CONFIG_MOTORS_DEFAULT_IDLE_THRUST=0` so only the app arms, and armed motors
  stay still until flight. No core source file is modified.
* **Sensors**: the Multi-ranger driver writes five VL53L1 ranges every 100 ms
  (32767 mm = no valid target); the Flow deck writes the down range every 25 ms
  and flow every 10 ms. They are published as log variables.

## 2. Firmware files and APIs reused

| Purpose | API (header) | Used in |
|---|---|---|
| Arm / disarm / status | `supervisorRequestArming`, `supervisorCanArm`, `supervisorIsArmed`, `supervisorCanFly`, `supervisorIsFlying`, `supervisorIsTumbled`, `supervisorIsLocked`, `supervisorIsCrashed` (`supervisor.h`) | `ahover_actuator_*.c` |
| Takeoff / land | `crtpCommanderHighLevelTakeoffWithVelocity`, `…LandWithVelocity`, `…IsTrajectoryFinished`, `…IsStopped`, `…Stop` (`crtp_commander_high_level.h`) | `ahover_actuator_flight.c` only |
| External control | `commanderGetActivePriority`, `commanderGetInactivityTime`, `commanderRelaxPriority` (`commander.h`) | `ahover_flight.c` |
| Sensor values | `logGetVarId`, `logVarIdIsValid`, `logGetFloat/Int/Uint` (`log.h`) on `range.*`, `motion.*`, `stateEstimate.*`, `kalman.varPX/varPY/varPZ/varZ`, `pm.vbat` | `ahover_sensors.c` |
| Decks, Kalman reset | `paramGetVarId`, `PARAM_VARID_IS_VALID`, `paramGetUint`, `paramSetInt` (`param.h`) on `deck.bcFlow2`, `deck.bcMultiranger`, `kalman.resetEstimation` | `ahover_flight.c` |
| USB / low battery | `pmIsChargerConnected`, `pmIsBatteryLow` (`pm.h`) | `ahover_sensors.c` |
| Readiness | `sensorsAreCalibrated`, `stateEstimatorGetType`, `controllerGetType` | `ahover_flight.c` |
| Bluetooth/USB commands | `appchannelReceiveDataPacket`, `appchannelSendDataPacket` (`app_channel.h`) | `ahover_link.c` |
| Onboard log download | `memoryRegisterHandler`, `MEM_TYPE_APP` (`mem.h`) | `ahover_datalog.c` |
| EEPROM summary | `storageStore`, `storageFetch` (`storage.h`) | `ahover_summary.c` |
| LEDs | `ledseqRegisterSequence`, `ledseqRun`, `ledseqStop` (`ledseq.h`) | `ahover_led.c` |
| RTOS | `STATIC_MEM_TASK_ALLOC/CREATE`, `NO_DMA_CCM_SAFE_ZERO_INIT`, `vTaskDelayUntil`, `xSemaphoreCreateMutexStatic`, `systemWaitStart` | all tasks |

Verified details that matter:

* `range.h` documents `rangeGet()` as returning meters; `range.c` returns mm.
  The app reads the `range.*` log variables (uint16 mm) instead.
* `logGetFloat()`/`paramGetInt()` `ASSERT` on invalid IDs: all IDs are
  validated once and a missing one leads to `FAULT`, not a crash.
* `PARAM_VARID_IS_VALID(x)` does not parenthesise its argument.
* The API surface used is identical between this checkout and the `2026.08`
  release tag (by `git diff`; the only difference is a console change).

## 3. App design

```
src/
  ahover_config.h        tunables and limits (compile-time defaults)
  ahover_types.h         states, reasons, snapshot, system status, plan
  ahover_main.c/.h       appInit(), params + log group "ahover"
  ahover_sensors.c/.h    acquisition task (10 Hz), snapshot, log records, runs watchdog
  ahover_flight.c/.h     state machine task (20 Hz)
  ahover_watchdog.c/.h   lands if the flight task stalls while airborne
  ahover_link.c/.h       app-channel command task (STATUS, LAND)
  ahover_summary.c/.h    last-session summary in EEPROM, log group "ahvLast"
  ahover_safety.c/.h     PURE: preflight checks, in-flight monitor, convergence
  ahover_trigger.c/.h    PURE: start gesture detector
  ahover_ringlog.c/.h    PURE: record ring + download image format
  ahover_proto.c/.h      PURE: app-channel protocol encoding
  ahover_rangestats.c/.h PURE: per-sensor ranging statistics (diagnostics)
  ahover_datalog.c/.h    ring storage (CCM + RAM), MEM_TYPE_APP handler
  ahover_actuator.h      the only arm/fly interface
  ahover_actuator_flight.c   supervisor + HL commander (flight image only)
  ahover_actuator_bench.c    simulation, keeps supervisor disarmed (bench image)
  ahover_led.c/.h        LED patterns
test/                    host unit tests for the PURE modules (252 checks)
tools/ahover_ble.py           Bluetooth LE remote (status, ranges, diag, land, emergency stop)
tools/ahover_download_log.py  download + decode the onboard log over USB
```

Sensor acquisition and flight logic are separate tasks; the flight task only
reads snapshots. The pure modules take observation structs (`ahoverSnapshot_t`,
`ahoverSystemStatus_t`) and return verdicts, which is where assume-guarantee
contracts and a runtime supervisor can plug in later.

### State machine

| State | What happens | Exits |
|---|---|---|
| INIT | wait IMU calibration, require Flow deck v2, Multi-ranger, Kalman, PID; initial convergence (non-fatal) | IDLE, or FAULT (≤ 30 s) |
| IDLE | disarmed (external arming reverted, stale external setpoint priority released). Gesture accepted only if `ahover.enable=1` and the gate checks pass | PREFLIGHT |
| PREFLIGHT | 5 s countdown → Kalman reset → convergence → final checks → arm → wait `canFly` | TAKEOFF; any failure: disarm → IDLE, `enable` cleared |
| TAKEOFF | HL takeoff to `height` at `upRate` | HOVER, LAND, FAULT |
| HOVER | hold takeoff x/y, height, heading for `hoverTime` | LAND, FAULT |
| LAND | HL landing at `downRate`, motors stop at touchdown, disarm when the supervisor reports not flying | DONE, FAULT |
| DONE | disarmed, log frozen, **no automatic repeat** | IDLE when `ahover.enable` is set again |
| FAULT | latched until reboot; the app sends no flight commands | – |

Responses: recoverable conditions → controlled **LAND** (red LED on). If the
supervisor stops the flight (tumble, emergency stop) or someone else takes
control (section 4.6), the app goes to **FAULT** and stops commanding. The app
never disarms in the air; its only motor-stop command is a backstop when a
landing overruns by 5 s (the drone should already be down).

### Safety checks (`src/ahover_config.h`)

Gate (before the gesture is accepted): IMU calibrated, both decks, Kalman,
PID, fresh sensor data, finite estimate, **USB unplugged** (flight image),
battery ≥ 3.80 V and not low, level (≤ 5°), on the ground (down range
≤ 0.15 m), front/back/left/right clear ≥ 0.30 m **with hold** (section 3.1),
supervisor can arm and is not tumbled/locked/crashed, **no external setpoint
source active**.

Final (after the Kalman reset): all of the above + up clearance ≥ height +
0.5 m + estimate at origin (|x|,|y| ≤ 0.1 m, z ∈ [−0.1, 0.15] m) + converged
(spread of `kalman.varPX/PY/PZ` < 0.001 over ≥ 2 s, as in cflib) + height
variance `kalman.varZ` ≤ 0.01 m².

In flight (TAKEOFF/HOVER; must persist for the stated time) → LAND:

| Condition | Limit |
|---|---|
| sensor snapshot stale | > 500 ms |
| estimate not finite | immediate |
| **estimate jump** (filter reset/divergence) | > 0.10 m + 1 m/s × Δt between samples |
| **height variance** `kalman.varZ` | > 0.01 m² for 200 ms (a reset gives 1.0) |
| **hand/object above** (operator land) | up < 0.30 m for 200 ms |
| battery | < 3.30 V for 1 s, or PM low-power |
| roll/pitch | > 20° for 300 ms |
| ceiling | z > height + 0.3 m for 200 ms |
| speed | > 1.0 m/s horizontal or vertical for 300 ms |
| geofence | > 0.5 m from takeoff point for 300 ms |
| side obstacle (above 0.15 m) | < 0.30 m for 150 ms |
| altitude band (HOVER) | \|z − h\| > 0.15 m for 1 s |
| z vs tilt-compensated ToF | > 0.30 m for 1 s |
| down range invalid | 500 ms |
| **range sensor frozen** (above 0.15 m) | Multi-ranger or down ToF unchanged > 1.5 s |
| flow quality (above 0.15 m) | `motion.squal` < 5 for 2 s |
| estimator or controller switched | immediate |
| `ahover.land` / BLE LAND | immediate |
| airborne time | > 60 s |

In flight → **FAULT** (app yields): supervisor tumbled/locked/crashed or not
`canFly`; external setpoint source active; HL planner stopped by someone else.

### 3.1 Horizontal clearance: flicker, hold and bench diagnostics

**Why the check flickered.** `multiranger.c` keeps only VL53L1 readings with
status `RANGE_VALID` and reports every other status (sigma fail, signal fail,
wrap-around, min-range clipped, …) as 32767 = "no target". It sets no distance
mode, timing budget or ROI, so each side sensor uses its full ~27° cone a few
cm above the floor. A weak or grazing target (the floor at a shallow angle, a
table edge, a cable, a thin or dark object) therefore alternates between "valid,
closer than 0.3 m" and "no target" from sample to sample. The old gate judged
each sample alone, so it flapped. A real object close to 0.30 m whose noise
crosses the threshold also flaps, but stays valid. `ahover_ble.py diag` tells
these apart (section 4.4).

**Hold (both images).** A direction becomes blocked on the first sample closer
than the clearance and is released only after reading ≥ clearance + 5 cm (or
no target) continuously for 1 s. This can only add blocked time, so it is
strictly more conservative than before; it makes the decision stable
(`ahover.horizHeld`) and names the sensor in the console. It does not make a
start more likely: if a sensor keeps seeing something, the start stays blocked.

**Rejected:** requiring N consecutive close readings, or a median/majority
filter, before blocking. They would make the start more likely, but they also
hide real obstacles that only return a valid echo part of the time, which is
exactly the signature of the suspected cause. The in-flight check (150 ms
persistence, only above 0.15 m) is unchanged.

**Bench images: diagnostic-only.** In bench images (which cannot start the
motors) param `ahover.horizDiag` (default **1**) makes horizontal clearance
reported but not enforced: preflight failures go to `ahover.pfAdvisory` and
the console prints `[BENCH] diagnostic only, not enforced` with the sensor and
distance; in a dry run the in-flight check is recorded instead of landing.
Set `horizDiag = 0` to test the clearance landing on the bench. **Flight
images have no `horizDiag` parameter** (verified in the flash image) and
always enforce the check.

**If `diag` shows floor echoes on your takeoff surface**, the options are a
different takeoff spot or surface (matte/darker floors return less), or a
deliberate decision to lower `ahover.clearHoriz` (range 0.10–2.0 m) below the
floor-echo distance, accepting that walls closer than that are only caught in
flight above 0.15 m.

### Params (group `ahover`)

| Param | Default | Meaning |
|---|---|---|
| `enable` | 0 | 1 = accept the start gesture. Cleared at takeoff, on any abort, in FAULT |
| `land` | 0 | 1 = land now / cancel preflight (self-clearing); same as BLE LAND |
| `height` | 0.3 | target height m (0.2–1.5) |
| `hoverTime` | 10 | s (1–30) |
| `upRate`, `downRate` | 0.25, 0.2 | m/s (0.1–0.5) |
| `sampleHz` | 10 | acquisition + logging rate (5–50) |
| `vbatTakeoff`, `vbatLand` | 3.8, 3.3 | V |
| `clearHoriz`, `geofence` | 0.3, 0.5 | m |
| `flowSqualMin` | 5 | 0 disables the flow-quality check |
| `varZMax` | 0.01 | m², height-variance limit (0.0001–0.25) |
| `flightBuild` | – | read-only: 1 flight image, 0 bench image |
| `testStall` | 0 | bench images only: 1 = stall the flight task 1 s during a dry run (watchdog test) |
| `horizDiag` | 1 | bench images only: 1 = horizontal clearance diagnostic-only, 0 = enforced (section 3.1) |

Profile and limits are latched when PREFLIGHT starts. Values reset on reboot.

### Logs

Raw measurements: `range.*` (mm), `motion.deltaX/deltaY/squal`,
`stateEstimate.*`, `kalman.varZ`, `pm.vbat`. App status (group `ahover`):
`state`, `reason`, `pfPhase`, `trigger`, `pfFailed` (failing `AHOVER_PF_*`
bits, `ahover_safety.h`), `rangeValid`, `samples`, `snapAge`, `recCount`,
`airMs`, `flags` (bit 4 external setpoint source, bit 6 armed, bit 7 horizontal
clearance diagnostic-only), `pfAdvisory` (failing but not enforced),
`horizRaw` / `horizHeld` (blocked directions now / with hold; bit 0 front,
1 back, 2 left, 3 right). Last session
from EEPROM (group `ahvLast`): `valid`, `state`, `reason`, `flightBuild`,
`flights`, `records`, `airMs`, `maxZ`, `minVbat`, `maxDrift`, `maxTilt`.
Reason codes: `AHOVER_REASON_LIST` in `src/ahover_types.h` (0-based).

### Onboard log buffer

A session starts when the gesture is accepted and is frozen 2 s after DONE,
FAULT or an aborted preflight. Each record is 44 bytes: time, state, reason, six
ranges + validity, flow dx/dy/squal, position (mm), velocity (mm/s),
roll/pitch/yaw (0.01°), battery (mV). 180 records in CCM + 120 in main RAM =
300 records = **30 s at 10 Hz**; when full the oldest records are overwritten.
Sizes: `make AHOVER_LOG_CCM=… AHOVER_LOG_RAM=…` (the linker rejects sizes that
don't fit).

| RAM (measured from the build) | firmware alone | with this app |
|---|---|---|
| main RAM free | 22.7 kB | 15.8 kB |
| CCM free | 9.6 kB | 1.6 kB |

### LEDs

Front-right **green** = status, front-left **red** = warning.

| Pattern | Meaning |
|---|---|
| green blip every 2 s | idle, start not enabled |
| green 1 Hz | ready: do the gesture |
| red 1 Hz | enabled, but a gate check fails (`ahover.pfFailed`) |
| green solid while hand is above | gesture held: pull the hand away now |
| green fast blink | countdown / preflight: step back |
| green solid | flying |
| green + red solid | safety landing in progress |
| green double blink | done, landed, disarmed |
| red fast blink | FAULT (reboot required) |

The firmware's own patterns keep running (front-right red "alive" blink, blue
charging LED). While a Bluetooth client is polling, the firmware's link LEDs
(front-left green/red) flicker with the traffic and can mask the red patterns;
the BLE status line shows the same information.

---

## 4. Bluetooth LE (no Crazyradio)

### 4.1 What the nRF51 firmware 2022.03 provides

Checked in the `crazyflie2-nrf-firmware` sources at tag `2022.03` (your
release bundle `firmware-cf2-2022.03.zip` pairs STM32 2022.03 with nRF51
2022.03):

* BLE is built in by default (`BLE ?= 1`, Nordic S110 SoftDevice) and enabled
  at boot. It advertises as **"Crazyflie"** every 125 ms, never times out.
* GATT service `00000201-1c7f-4f9e-947b-43b7c00a9a08`. Characteristic
  `00000202-…` ("crtp"): write one whole CRTP packet (header byte + payload,
  ≤ 20 bytes); replies come back as notifications on the same characteristic.
* No pairing or passkey needed. One connection at a time. Connection interval
  20–40 ms, supervision timeout 4 s.
* BLE is switched off for the rest of the session only if a Crazyradio (ESB)
  packet is received, or if the STM32 sends a peer-to-peer radio broadcast.
  Without a Crazyradio, and with this app (no P2P), that never happens.
* Received packets go to the STM32 as `SYSLINK_RADIO_RAW`, exactly like radio
  packets.

### 4.2 Compatibility with this STM32 firmware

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

### 4.3 Commands

| Action | CRTP packet (hex) | Handled by |
|---|---|---|
| **Emergency stop** (motors off immediately, latched until power-cycle) | `91 03` | firmware supervisor (works even if the app has hung) |
| Land / cancel preflight | `D2 41 02` | this app (same as `ahover.land = 1`) |
| Status request | `D2 41 01`, then poll with `FF` | this app (19-byte reply, `ahover_proto.h`) |
| Ranges request | `D2 41 03`, then poll | this app: six distances, validity, blocked masks |
| Sensor statistics | `D2 41 04 <0..5>` / reset `D2 41 05` | this app: per-sensor counters (every sample) |
| Emergency-stop watchdog (optional dead-man) | `91 04` every < 1 s | firmware supervisor |
| Poll (lets queued replies out) | `FF` | ignored by the firmware |

The STM32 only sends a reply when it receives a packet, hence the polling.
Latency of a command: one BLE connection interval (20–40 ms) + syslink +
supervisor update (25 Hz), roughly 50–100 ms.

### 4.4 Mac tool

```sh
python3 -m pip install bleak
cd ~/Desktop/EECS149/crazyflie-firmware/examples/app_autonomous_hover
python3 tools/ahover_ble.py scan                   # note your drone's address
python3 tools/ahover_ble.py --address <ADDR> status --watch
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

`monitor` shows two lines: app status (failing checks by name) and the six
distances, e.g. `L  254 ok<CLR` (valid, closer than the clearance), `B  --- nt`
(no target), plus `now:` / `held:` blocked directions. `ranges` prints the same
line per reading (optionally to CSV). `diag` resets onboard per-sensor
counters, collects every sample for N seconds (the 4 Hz poll alone would miss
short events), then prints per sensor: samples, valid %, blocked count,
valid/no-target flips, spikes (> 100 mm jumps), min/max, and a verdict:
INTERMITTENT RETURN, NOISE AT THE LIMIT, ISOLATED SPIKES or OBSTACLE.

`monitor --deadman` additionally sends the supervisor's emergency-stop watchdog:
if the program exits or Bluetooth drops, the motors stop within 1 s (latched).
That is a reasonable fail-safe for 0.3 m flights inside an enclosure, not for
1 m over a hard floor. On the ground it only means a reboot.

### 4.5 Phone fallback

With **nRF Connect for Mobile** (free, Nordic Semiconductor; iOS/Android):
connect to "Crazyflie", open service `00000201-1C7F-…`, characteristic
`00000202-1C7F-…`, and write the byte array `9103` (emergency stop) or `D24102`
(land). Save them as presets. Only one central can be connected, so use either
the phone or the Mac. **Do not use the official Crazyflie phone apps** with this
firmware: they stream joystick setpoints (section 4.6).

### 4.6 Does Bluetooth interfere with the high-level commander?

| Event | Effect on the STM32 | App response |
|---|---|---|
| BLE connect / disconnect | none (no CRTP packets) | – |
| Status polling, LAND | CRTP tasks at priority 2; stabilizer at priority 5 unaffected | – |
| Emergency stop `91 03` | supervisor → locked, motors off | FAULT |
| **Streamed setpoints** (CRTP port 3/7, e.g. official phone apps, a gamepad in cfclient) | outrank the HL commander, **stop the planner**, keep control until relaxed; when the stream stops the supervisor levels after 0.5 s and stops motors after 2 s | in flight: FAULT (yield). On the ground: start blocked; the priority is released after 2 s without setpoints |
| HL commands from a client (port 8, e.g. stop) | change or stop the trajectory | planner stopped in flight → FAULT |
| Parameter writes (e.g. `kalman.resetEstimation`, `stabilizer.controller`) | estimator reset / controller switch | estimate jump / variance / switch checks → LAND |
| Arming command from a client | supervisor armed | reverted outside a flight session |

The tool and the phone presets send only the packets in 4.3, so the onboard
high-level commander remains the only setpoint source.

## 5. No dependence on radio, USB or keepalives

* Setpoints are generated onboard by the HL commander at 100 Hz; the
  supervisor's commander watchdog (0.5 s / 2 s) is fed by them.
* The supervisor's emergency-stop watchdog is inactive until a client sends
  `91 04`; the app and the tools never do (unless `--deadman`).
* Console output (`DEBUG_PRINT`), parameter-change notifications and app-channel
  replies use non-blocking queue sends: with no link they are dropped.
* Losing BLE (range, Mac asleep) has no effect on the flight.

## 6. Bounded execution times

| Phase | Bound (default plan / worst case with param limits) |
|---|---|
| INIT | ≤ 20 s for IMU calibration, ≤ 30 s overall → IDLE or FAULT |
| Estimator convergence | ≥ 2 s (20 samples ≥ 100 ms apart), ≤ 10 s |
| PREFLIGHT | ≤ 25 s (5 s countdown + 0.3 s + ≤ 10 s + ≤ 2 s arm) → TAKEOFF or IDLE |
| TAKEOFF | ≤ h/v_up + 3 s: 4.2 s / 18 s |
| HOVER | `hoverTime`: 10 s / 30 s |
| Airborne cap | 60 s after the takeoff command → LAND (independent of the above) |
| LAND | HL landing h/v_down (planned from the setpoint, ≤ plan height): 1.5 s / 15 s; backstop motor stop at +5 s |
| Touchdown confirmation | ≤ 6 s → DONE (disarmed) or FAULT |
| Flight task stall | watchdog lands after 0.5 s |
| **Takeoff command → motors off** | **≈ 13 s nominal, ≤ 21 s bound at the default plan / ≤ 68 s worst case** |
| IDLE, DONE, FAULT | unbounded by design; disarmed, no flight commands |

## 7. Fault handling

| Problem | Detected by | Response |
|---|---|---|
| Range reading "no target" | 32767 / > 4 m | treated as clear (nothing in range) |
| Weak/grazing echo flickering valid ↔ no target | preflight hold | start blocked until clear ≥ 1 s; `diag` names the sensor |
| Very close object (< ~4 cm) or weak target | driver reports it as "no target" (only `RANGE_VALID` kept) | not detected by the clearance check: known limitation of `multiranger.filterMask` |
| Dead up sensor | gesture needs valid close readings seconds before takeoff | no start |
| Multi-ranger / ToF driver hung (values frozen) | unchanged > 1.5 s in flight | LAND |
| Downward range invalid | 0.5 s | LAND |
| Poor flow texture | `squal` < 5 for 2 s | LAND |
| Sensor task stalled | snapshot > 0.5 s old | LAND |
| Flight task stalled | watchdog in the sensor task | LAND (commanded by the watchdog) |
| Both app tasks stalled | – | BLE emergency stop (firmware), supervisor tumble cut-off |
| Excessive drift | geofence 0.5 m (estimate), side clearance 0.3 m (independent ToF), speed 1 m/s | LAND |
| Low battery | < 3.8 V resting: no start; < 3.3 V for 1 s or PM low in flight | LAND |
| Estimate NaN / jump / large height variance / mismatch with ToF | monitor | LAND |
| Kalman reset by the firmware's own out-of-bounds supervisor | jump + variance checks | LAND |
| Estimator or controller switched | status check | LAND |
| External setpoints or planner stopped by a client | commander priority / planner state | FAULT (yield) |
| Tumble / emergency stop | supervisor (motors already off) | FAULT |
| Firmware assert | `assertFail()` stops motors and reboots | after reboot `enable = 0`: stays idle |

Known limitation: with only optical flow, x/y drift of the *estimate itself*
is not observable; the side ToF sensors are the independent check. Fly inside
a contained area (section 14).

## 8. Start and landing gestures: accidental activation and failure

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
| Flying under a low object | up < 0.3 m → LAND (safe direction) |
| Hand used to land near spinning props | use a clipboard or BLE land instead |
| Multiple drones, BLE land/e-stop to the wrong one | tool requires `--address` when several are in range; check `status` first |

## 9. Telemetry after landing

* **RAM log** (300 records): frozen 2 s after DONE/FAULT; plugging USB in does
  not reset the STM32, and the log stays readable even in FAULT or after an
  emergency stop. Download **before** power-cycling:
  `python3 tools/ahover_download_log.py --raw f1.raw --csv f1.csv`.
* **EEPROM summary** (survives power-off, e.g. a battery knocked out): read
  log group `ahvLast` in cfclient after reconnecting. Written at the end of
  each session, on the ground or after the supervisor stopped the motors.
  A firmware assert reboots before it is written.
* **Bluetooth status** works after landing too (`status`).

## 10. Build (macOS)

```sh
cd ~/Desktop/EECS149/crazyflie-firmware/examples/app_autonomous_hover
make -j8                    # bench image  -> cf2_ahover_bench.bin
make -j8 AHOVER_FLIGHT=1    # flight image -> cf2_ahover_flight.bin
make -j8 AHOVER_FLIGHT=1 AHOVER_HEIGHT=1.0   # optional compile-time defaults
make -C test                # host unit tests (no hardware)
python3 tools/ahover_ble.py selftest        # after make -C test
```

Prerequisites (present on this Mac): Arm GNU toolchain, `dfu-util`, GNU
`coreutils`/`gnu-sed`. Otherwise `brew install --cask gcc-arm-embedded` and
`brew install dfu-util coreutils gnu-sed`. Python: `cflib` (log download),
`bleak` (Bluetooth).

## 11. Firmware compatibility: STM32 (this repo) vs nRF51 2022.03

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

## 12. Back up, flash and restore the STM32 over USB DFU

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

# flash the bench image (DFU mode again)
cd ~/Desktop/EECS149/crazyflie-firmware/examples/app_autonomous_hover
dfu-util -d 0483:df11 -a 0 -s 0x08004000:leave -D cf2_ahover_bench.bin
```

Unplug USB, connect the battery, switch on. (`dfu-util` may print "Invalid DFU
suffix signature"; expected for `.bin` files.) Restore, either from the backup:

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

## 13. Starting a flight

1. **Enable over USB**: battery in, power on, plug USB, cfclient on
   `usb://0`. Check `ahover.flightBuild = 1` and `ahover.state = 1`. Set
   `height`/`hoverTime` if needed, then `ahover.enable = 1` (red blink: USB
   connected). Disconnect cfclient and **unplug USB**.
2. **Connect the emergency link**: `python3 tools/ahover_ble.py --address
   <ADDR> monitor` on the Mac (or nRF Connect on a phone). Confirm the status
   line shows IDLE.
3. Place the drone on a level, textured floor inside the test area. Green 1 Hz
   blink = ready.
4. **Gesture**: hand (or book) ~10 cm above the drone; after 1 s the green LED
   turns solid; pull it away within 3 s total.
5. **Step back** during the 5 s fast blink; keep a finger on SPACE. Then the
   estimator resets, the final checks run, the drone arms and takes off.
6. During flight: `l` (BLE land), a clipboard ≤ 0.3 m above the drone (land),
   or SPACE (emergency stop).
7. After landing (green double blink): plug USB in (do not power off),
   download the log.

## 14. Emergency intervention (existing hardware only)

1. **Primary: Bluetooth emergency stop** (`91 03`, SPACE in `monitor`).
   Handled by the firmware supervisor, independent of the app; motors stop in
   ~0.1 s. The drone falls from its current height, which is why first flights
   are at 0.3 m over a soft, textured surface.
2. **Bluetooth land** (`l`): controlled descent through the app.
3. **Clipboard above the drone** (< 0.3 m): controlled landing, no electronics
   needed, but it depends on the app and the up sensor.
4. **Supervisor tumble cut-off** (always on): tilted > 60° for 1 s or upside
   down for 0.1 s stops the motors. Last resort: knock it over with a soft
   object (foam board, pillow). Impact (g-force) detection is off by default
   (`supervisor.crashDetectGs = 0`); you may set it (e.g. 4) before flights.
5. **Containment** with household materials: a 1.5 × 1.5 m area bounded by
   soft barriers (bed sheet or mosquito net over chairs, cushions, cardboard),
   textured blanket or rug as floor, ceiling clearance ≥ 1.5 m. Keep the inner
   free space ≥ 1.2 m wide so the 0.3 m side clearance and 0.5 m geofence don't
   trip on the walls.
6. **Built-in bounds** stay active regardless: max 60 s airborne, geofence,
   ceiling, battery.

## 15. Staged test procedure

Each stage has a pass gate. **No propellers before Stage 5, and no flight
before the bench image (Stages 1–3) and the emergency stop on spinning motors
(Stage 4) have passed.**

**Stage 0 – Backup.** Section 12 backup and `xxd` check.

**Stage 1 – Bench image, props OFF, USB + cfclient (sensors, compatibility).**
Flash `cf2_ahover_bench.bin`. Pass when: `ahover.flightBuild = 0`,
`ahover.state = 1` (IDLE), no fault LEDs; `pm.vbat` 3.7–4.2 V, `pm.state` 1
or 2 with USB; `deck.bcFlow2 = 1`, `deck.bcMultiranger = 1`; `ahover.samples`
+10/s; `range.*` follow your hand (32767 = nothing); `range.zrange` small on the
desk (≤ 150 mm); `ahover.horizDiag = 1`; `motion.*` react over texture; `stateEstimate.*` follow
motion; `kalman.varZ` ≤ 0.01 after the drone sat still a few seconds (note the
value); `ahvLast.valid` = 0 on the very first boot.

**Stage 2 – Bluetooth link, bench image, props OFF, USB unplugged** (on
battery; unplugging is what guarantees the firmware uses the radio/BLE link).
`scan` finds the drone (note the address); `status --watch` shows IDLE at 2 Hz;
walk to your operator position (≥ 2 m) and keep `status --watch` running for
2 min without "no status reply". Then place the drone on the floor at the
intended takeoff spot and run `diag --seconds 30`. Pass: no dropouts, and
either no horizontal sensor blocks, or you know which one and why (section 3.1).

**Stage 3 – Bench dry runs, props OFF** (set `ahover.enable = 1` over USB
first, then unplug USB so the BLE tool works; set `testStall` the same way).
1. Desk run: gesture → countdown → `would arm` → `would take off` →
   TAKEOFF_TIMEOUT → LAND → DONE (BLE status shows each state).
2. Carried run: tape the drone to the end of a ~50 cm ruler along a motor arm
   (between two side sensors), hold at arm's length, lift to ~0.3 m within 2 s
   of "would take off", hold steady: HOVER 10 s → LAND → DONE.
3. One safety path per run during carried HOVER: BLE `land` (OPERATOR_LAND),
   book above (OBSTACLE_UP), 0.6 m sideways (GEOFENCE), tilt > 20°
   (TILT_EXCESSIVE), `ahover.testStall = 1` (WATCHDOG_LAND), and wall
   < 0.3 m: first with `horizDiag = 1` (console `[BENCH] diagnostic only`, no
   landing), then with `horizDiag = 0` (OBSTACLE_HORIZONTAL landing).
4. Cancel: cover again during the countdown → cancelled, `enable` cleared.
5. BLE `estop` during carried HOVER → supervisor locked → FAULT. Reboot.
6. Plug USB after each run, download the log, check states/reasons; read
   `ahvLast` after a power cycle.
Pass: every case ends in the expected state and reason.

**Stage 4 – Flight image, props OFF (emergency stop on real motors).**
Flash `cf2_ahover_flight.bin`. Hold-down not needed (no props, no lift).
1. With USB connected and `enable = 1`: red blink, gesture ignored.
2. Unplug, `monitor`, gesture: motors spin up during TAKEOFF; press SPACE:
   motors stop immediately; FAULT. Reboot. Repeat 3×.
3. Same, but press `l`: landing runs, motors stop on their own, DONE. 3×.
4. No intervention: TAKEOFF_TIMEOUT → landing → motors stop → DONE.
Pass: 3/3 emergency stops stop the motors within a fraction of a second, 3/3
BLE landings complete. **Only now proceed to flight.**

**Stage 5 – First contained flight: 0.3 m, 5 s.** Propellers on, fully charged
battery (≥ 4.0 V resting), inside the enclosure (section 14), `hoverTime = 5`,
`monitor` running with a finger on SPACE (`--deadman` optional at this
height). Stand outside the enclosure, not above it. Download and check:
z ≈ 0.3 m, x/y drift < 0.2 m, vbat sag, `kalman.varZ` behaviour.

**Stage 6 – 0.3 m, 10 s**, three consistent flights; once each: BLE land
mid-hover, clipboard land.

**Stage 7 – 0.5 m, then 1.0 m** (`ahover.height`, or build with
`AHOVER_HEIGHT=1.0`). Preflight requires up clearance ≥ height + 0.5 m. At
1.0 m prefer BLE land over emergency stop unless the drone is heading for a
person or object.

## 16. Verification status

Done here, without hardware:

* Bench and flight images compile with `-Werror` against this repo; app-config
  sets `CONFIG_MOTORS_REQUIRE_ARMING=y`, idle thrust 0 (the flight actuator
  refuses to compile otherwise).
* Bench image: app objects reference no `crtpCommander*` function and never
  request arming.
* Images are linked at `0x08004000` (as is the 2022.03 release image).
* 252 host unit-test checks pass (gesture, preflight, monitor incl. jump /
  variance / frozen sensors / external control, clearance hold and bench
  advisory, range statistics, convergence, ring log, protocol). The Python log
  decoder and BLE decoders (status, ranges, statistics) reproduce C-generated
  data (`ahover_ble.py selftest`).
* Flight flash image contains no `horizDiag`/`testStall` parameter; bench
  image does.
* nRF51 2022.03 BLE and syslink behaviour checked in its source; STM32 side
  checked in this repo.

Not yet verified: anything on the drone, including that your nRF51 advertises
over BLE, BLE range in your room, and the thresholds (`kalman.varZ`, flow
quality, range mismatch, battery). Stages 1–4 exist to verify these before
flight.
