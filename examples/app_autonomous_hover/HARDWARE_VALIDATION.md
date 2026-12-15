# Hardware validation procedure

InspectionDrone app on the Crazyflie 2.1 (Flow deck v2 + Multi-ranger, no
Crazyradio). This is the procedure for taking the firmware in this directory
from "passes on the Mac" to "flies along a wall under its contracts".

**Status: nothing below has been run on the drone yet.** The firmware has been
compiled, and its logic has been tested on the Mac against a model drone
(`make -C test`). Every expected result in this document is what the code and
the model say should happen. Where the drone disagrees, the drone is right:
stop, write down what happened, and do not go on to the next stage.

How it works and why is in [README.md](README.md). This file is only what to
do, in order.

## Rules

1. **No propellers until Stage 4.** Stages 1–3 are done with the propellers
   off.
2. **Stages in order, each gate passed before the next.** A stage that fails is
   repeated after the fix, from its start.
3. **One change at a time.** New firmware, new parameters or a new place: go
   back one stage.
4. **From Stage 3 on, `monitor` is connected and a finger is on SPACE** before
   `s` is pressed. If Bluetooth is not connected, do not start.
5. **Every run is downloaded, checked and filed** before the next run, and
   before the drone is switched off (the log is in RAM).
6. **A run starts only with `s` in `monitor`**, pressed by the person with the
   finger on SPACE, standing back, after the status line shows `READY: press
   s`. The drone accepts it only in IDLE with every start check passing, and
   after each run returns to IDLE and waits for the next `s`: one key press is
   one run. Do not leave `monitor` connected and unattended.

Stop a flight (fastest first): **SPACE** in `monitor` (motors off at once, the
drone drops, reboot needed) · **`l`** in `monitor` (controlled landing) ·
a clipboard held less than 0.3 m above the drone (controlled landing, no
electronics).

## Setup, once

```sh
cd ~/Desktop/EECS149/crazyflie-firmware-initial/examples/app_autonomous_hover

# tools: Arm compiler, DFU flasher, and a Python with cflib (USB) and bleak (Bluetooth)
brew install --cask gcc-arm-embedded
brew install dfu-util coreutils gnu-sed
python3 -m venv .venv && .venv/bin/pip install cflib bleak     # skip if .venv exists

PY=.venv/bin/python        # used in every command below
mkdir -p flights           # logs and reports go here (ignored by git)
```

Back up the drone's flash before the first flash. DFU mode: USB cable in the
Mac but not in the drone, battery disconnected, hold the power button while
plugging the cable into the drone, keep holding about 5 s until the blinking
changes to its second rate, release. `dfu-util -l` tells you whether it
worked.

```sh
dfu-util -l                                   # must list [0483:df11]
mkdir -p ~/cf_backup
dfu-util -d 0483:df11 -a 0 -s 0x08000000:1048576 -U ~/cf_backup/cf2_stm32_full_backup_2022.03.bin
```

Restoring it: README section 17.

## The run loop

Every run from Stage 2 on is these steps. `<run>` is a name such as `s2a`.

```sh
# 1. only if the run changes parameters: cable in, then
$PY tools/ahover_usb.py set insp.missionS=5 insp.cruise=0      # only what the stage asks for
#    must print "parameters consistent"; "checks" may list only USB (the cable) and,
#    until the drone is in place, ON_GROUND / CLEAR_HORIZONTAL / LEVEL

# 2. unplug the cable. Then, in a second terminal that stays open:
$PY tools/ahover_ble.py --address $CF monitor
#    s = start, SPACE = emergency stop, l = land, d = save the log, q = quit

# 3. place the drone; when the status line shows "READY: press s", stand back, press s.
#    The tool prints the drone's answer: "accepted", or the reason it refused.
# 4. after DONE (green double blink) the drone returns to IDLE by itself, about 2 s later.
#    Press q, then (the next run's s would overwrite the log):
$PY tools/ahover_ble.py --address $CF log --csv flights/<run>.csv --raw flights/<run>.raw
$PY tools/insp_check_flight.py flights/<run>.csv
$PY tools/insp_plot_flight.py flights/<run>.csv --open
```

* Parameters stay as set until the drone is switched off, for every run in
  between. After a reboot everything is back at the values compiled into the
  image.
* Start: green LED blinking once a second = ready (red once a second: a check
  fails, `monitor` names it). `s` in `monitor`. Fast green blinking for 5 s:
  stay back; `l` or a hand above the drone cancels.
* Several runs in a row without reconnecting: instead of q + `log`, press `d`
  in `monitor` after DONE (it saves `insp_log_<time>.csv` and `.json`; move them
  to `flights/<run>.*`; no raw image), then `s` for the next run. Changing
  parameters still needs q, the cable, and reconnecting.
* Placement: level, on a textured floor, **a flat hard wall on its left and
  parallel to it**. The heading it is placed with is "yaw 0" for the flight.
* `insp_check_flight.py` prints the mode sequence, each assumption and
  guarantee, and ends with `Verdict on sensed data: ...`. Exit code 0 = no
  guarantee broken, 1 = a guarantee broken, 2 = no flight in the log.
* `insp_plot_flight.py` writes `flights/<run>.html`: controller mode over
  time, one lane per contract, both margins against d_min and the standoff,
  commanded against estimated velocity, attitude, battery, flow quality and
  the age of the readings. Point at the plot to read one step.

## Stage 0 – On the Mac

```sh
make -C test                       # each C program reports its checks with 0 failed; each tool "selftest OK"
make -j8                           # -> cf2_insp_bench.bin
make -j8 AHOVER_FLIGHT=1           # -> cf2_insp_flight.bin
```

**Gate:** all host tests pass, both images build, the flash backup exists.

## Stage 1 – Bench image on USB: does the core see what a tape measure sees?

Propellers off. Put the drone in DFU mode (as for the backup), then:

```sh
make dfu                           # flashes cf2_insp_bench.bin to 0x08004000
```

Unplug, connect the battery, switch on, plug the cable back in.

```sh
$PY tools/ahover_usb.py show
```

Expect `image BENCH`, `state IDLE`, `parameters consistent`,
battery 3.7–4.2 V, and the `insp.*` defaults (`cruise` 0, `endX` 2, `missionS`
10, `tkoffH` 0.8, `wDMin` 0.2, `wBuf` 0.3, `fDMin` 0.2, `fBuf` 0.3; floats
print with rounding noise, e.g. 0.30000001).

```sh
$PY tools/ahover_usb.py watch --csv flights/s1_bench.csv      # Ctrl-C to stop
```

One line, updated ten times a second: `IDLE preview wall 1.203 m ok floor
0.031 m BAD age 43/12 ms lat 2 ms roll … pitch … yaw … vbat … squal … step …
us`. "preview" means the core's perception is running on the ground; `ok`/`BAD`
is the validity the contracts would use; `lat` is the time from the snapshot
to the core's output (latency contract GL1).

1.1 and 1.5 are the experimental validation of the sensor accuracy assumption
EA1 (README section 4.1): **every valid reading within 10 % of the true
distance**. Nothing onboard can check it, so record each distance and let the
tool judge every reading against the tape:

```sh
$PY tools/ahover_usb.py watch --seconds 15 --csv flights/s1_wall_030.csv     # wall at 0.30 m by tape; then 050, 085, 120, 180
$PY tools/insp_sensor_accuracy.py wall flights/s1_wall_030.csv=0.30 flights/s1_wall_050.csv=0.50 \
    flights/s1_wall_085.csv=0.85 flights/s1_wall_120.csv=1.20 flights/s1_wall_180.csv=1.80
$PY tools/insp_sensor_accuracy.py floor flights/s1_floor_010.csv=0.10 ...    # 1.5, the same way
```

| # | Do | Expect | Measured |
|---|---|---|---|
| 1.1 | Drone on a box about 0.5 m high, flat wall on its left, parallel. Wall at 0.30 / 0.50 / 0.85 / 1.20 / 1.80 m by tape (sensor face to wall), one recording each | `wall … ok`; `insp_sensor_accuracy.py wall` PASS: every reading within 10 % | worst error per distance: 2026-12-14, extra point at **0.10 m** (left, drone on the table, Bluetooth `live`, cm resolution): steady **0.11 m** (16 of 17 lines; one 0.10), i.e. about +1 cm, **reads long, at or past 5 %** (±5 mm allowed at 0.10 m); inside the core's 0.05 m wall bound. Right sensor: **not measured**, assumed the same (it is not used by the contracts). Standard distances 0.30–1.80 m and a `ranges` mm recording: not done yet |
| 1.2 | Wall beyond 1.9 m; then a hand flat over the left sensor | `wall … BAD` both times | |
| 1.3 | Turn the drone more than 20° in yaw (yaw is from the heading at switch-on here) | `wall … BAD`; back inside 20°: `ok` | 2026-12-14, Bluetooth `live`, wall at 0.10 m: invalid (`0.00!`) while yaw fell from 33° to 20.9°; valid (`0.10`) from 19.4° on. As expected |
| 1.4 | Tilt it more than 35° | wall and floor `BAD` | |
| 1.5 | Hold it level 0.10 / 0.30 / 0.50 / 0.80 / 1.20 m above the floor you will fly over (tape to the ToF's face), one recording each | `floor … ok`; `insp_sensor_accuracy.py floor` PASS | worst error per height: 2026-12-14, extra point at **0.39 m** by tape (Bluetooth `live`, cm resolution; level, roll/pitch < 1°, squal 71–116): steady **0.42 m** (13 of 13 lines), i.e. +2.5 to +3.4 cm, **6–9 % long: FAILS 5 %** (±1.95 cm allowed), at or just over the core's 0.03 m floor bound. Reads long like the wall (+1 cm at 0.10 m). To check: was the tape taken from the Flow deck sensor face? If so, EA1 fails for the floor: correct the offset or widen eps once 0.30 / 0.50 / 0.80 / 1.20 m show whether it is constant. Standard heights and a `ranges` mm recording: not done yet |
| 1.6 | Watch the ages, `lat` and the step time for a minute. Then the drivers' own delay (AL1), an upper bound: film the drone and the `watch` terminal together at ≥ 120 fps and snap a card into the left beam | wall age 0–100 ms, floor age ≤ 25 ms, steady; `lat` a few ms, never above 50 (GL1); step max far below 100 000 µs (expect below 1000). The wall value changes within 0.3 s of the card on the video (this includes USB and the screen; more means the readings are older than the contracts assume: stop) | |
| 1.7 | Hold it 0.5 m above the flight floor | `squal` well above 30 | |
| 1.8 | Front and back sensors (horizontal clearance check, not the accuracy contracts; the front is all that stops the drone before an end wall). Board straight ahead at 0.15 / 0.30 / 0.50 m by tape (sensor face), then the same behind; `ahover_ble.py ranges --watch` (`F` / `B`, mm) | within 10 %; `ok<CLR` closer than 300 mm, `ok` beyond | 2026-12-14, front at **0.15 m**: **150–153 mm** (10 lines), 0 to +3 mm, at most +2 %: **PASS** (also within 5 %); `ok<CLR`, start blocked, as expected. Back at **0.19 m**: **190–192 mm** (10 lines), 0 to +2 mm, at most +1.1 %: **PASS** (also within 5 %); `ok<CLR`, start blocked, as expected. Both at 0.30 / 0.50 m: to do |

**Gate:** 1.1–1.7 as expected; both `insp_sensor_accuracy.py` runs PASS.
**Write the worst errors down:** they are the first real numbers for the
sensor accuracy the contracts assume (10 % of the distance since 2026-12-14, was 5 %; the absolute
bounds 0.05 m wall, 0.04 m floor), and they go back into the simulation. If a
reading is more than 10 % off on a flat matte wall, stop: the contracts'
clearance argument assumes it (EA1), and the onboard monitor cannot see a
sensor that is consistently off.

## Stage 2 – Bench image on battery: Bluetooth, then every mode by hand

Propellers off, cable out.

### 2A. The link (first time this Bluetooth path runs on hardware)

```sh
$PY tools/ahover_ble.py scan                   # macOS asks for Bluetooth permission the first time
CF=<the address it prints>                     # a UUID; it is specific to this Mac
$PY tools/ahover_ble.py --address $CF status
```

| # | Do | Expect | Measured |
|---|---|---|---|
| 2.1 | `status` | `full-size packets on "crtpdown"`, perhaps `skipped N packets`, then a status line with `IDLE`. If it says it is listening on "crtp" instead, add `--legacy` after `ahover_ble.py` from here on; everything works, in smaller pieces | |
| 2.2 | `$PY tools/ahover_ble.py --address $CF console` (Ctrl-C to stop) | the boot text, in whole lines | |
| 2.3 | `$PY tools/ahover_ble.py --address $CF live --csv flights/s2_live.csv` for 20 s, moving a hand toward the left sensor | the wall margin follows the hand. Note the records per second | |
| 2.4 | `$PY tools/ahover_ble.py --address $CF status --watch`, walk away with the Mac | note the distance at which replies stop. **That is also the range of the emergency stop** | |
| 2.5 | After run 2a below: download over Bluetooth, then plug the cable in and `$PY tools/ahover_download_log.py --raw flights/s2a_usb.raw --csv flights/s2a_usb.csv`, then `cmp flights/s2a.raw flights/s2a_usb.raw` | `cmp` prints nothing: both links deliver the same bytes. Note the bytes per second the Bluetooth download reported | |

**Gate 2A:** 2.1–2.5. Stage 4 needs the range from 2.4 to cover the whole
flight area from where you will stand.

### 2B. The runs

Bench image: after `s` and the countdown the console says `[BENCH]
would arm`, then `[BENCH] would start flying`. From then on **you are the
motors: carry the drone as the core commands.** Lift it to 0.8 m within 5 s,
then follow the wall and floor commands on the contract line of `monitor`.
One run per row, each through the run loop. Defaults unless the row says
otherwise.

| Run | Do | Expect | Result |
|---|---|---|---|
| 2a | Start 1.2 m from the wall. Lift, then hold about 0.5 m from wall and floor | TAKEOFF → GOVERNED (A9 ok) → LAND when the mission time is up; lower it to the floor → DONE. Verdict INCOMPLETE | |
| 2b | Start 0.4 m from the wall. Lift. (Then once 0.6 m from it: before the A9 change this was refused) | 0.4 m: REFUSED, reason A9. 0.6 m: GOVERNED, A9 ok | |
| 2c | In GOVERNED, move to about 0.23 m from the wall, then back out past 0.4 m | RETREAT (red LED on), then GOVERNED again | |
| 2d | Move inside 0.2 m, then back out | wall monitor shows `clearance`; landing, reason G9. Verdict FAIL (the checker exits 1: expected) | |
| 2e | Cover the left sensor for 3 s | HOVER after about 0.4 s, LAND 2 s later, reason A1/A2 | |
| 2f | Cover the left sensor for about 0.2 s | no HOVER; verdict ASSUMPTION VIOLATED | |
| 2g | Turn the drone 30° in yaw and hold | as 2e | |
| 2h | Cover the down sensor for 3 s | HOVER, then LAND | |
| 2i | Leave the drone on the floor after "would start flying" | takeoff timeout at 5.7 s, motors off at once | |
| 2j | Five runs, one each: hand ≤ 0.3 m above it · `l` in `monitor` · lift it above 1.1 m · carry it 1.6 m sideways · `ahover.horizDiag=0` and a book 0.25 m to its right | landing, reason: obstacle above · operator · ceiling · geofence · obstacle | |
| 2k | `ahover.testStall=1` | console `WATCHDOG: ... failsafe landing`; lower it to the floor → motors off | |
| 2l | SPACE in `monitor` | FAULT (red fast blink). Switch off and on | |
| 2m | `insp.cruise=0.3 insp.endX=1.0`. Walk forward along the wall at the pace `monitor` shows | GOVERNED → DONE at 1 m → LAND 2 s later. Verdict PASS | |
| 2o | Refusals, each with `s`: drone tilted about 10° · drone held in the air · `s` twice quickly · `s` again during the countdown · `s` just after DONE, before IDLE | refused: `LEVEL` · `ON_GROUND` · one countdown only (the second press is refused: PREFLIGHT) · refused: PREFLIGHT · refused: DONE (then, once IDLE, accepted). Nothing else happens; the status line stays IDLE for the refusals | |
| 2p | Three runs like 2a in a row without quitting `monitor`: `s`, run, DONE, `d`, `s`, ... | each run: DONE → IDLE after about 2 s, READY again, the next `s` accepted; console `mission N finished ...` with N = 1, 2, 3; three logs, each with one flight and verdict INCOMPLETE | |
| 2n | In GOVERNED, still about 1.5 m from the wall, put a card into the left beam about 0.6 m from the sensor, quickly, and hold it there for 1 s | wall monitor shows `accuracy`; landing, reason G1c/G2c: the reading jumped 0.9 m in 0.1 s, faster than the drone can move. Verdict FAIL. (A small jump, e.g. a card at 0.3 m in front of a wall at 0.5 m, is a 1 m/s approach as far as the drone can tell: no violation) | |

**Gate 2B:** every run shows the expected modes and reason on `monitor`, in
the checker's `Modes:` line and in the report's mode lanes; and every run's
check prints `setpoint wiring : ok: every setpoint matches its mode` (2n adds
`(1 held by a contract response)`). In every run except 2n the check's `GL
latency` line says `onboard ok`; note `insp.latMax` from `ahover_usb.py show`
after a few runs. This is the contracts evaluated in real time on the real
sensors. Only the motors are missing.

## Stage 3 – Flight image, propellers off: motors, emergency stop, landing

DFU mode, then:

```sh
make dfu AHOVER_FLIGHT=1           # flashes cf2_insp_flight.bin
$PY tools/ahover_usb.py show       # after switching on and plugging in: "image FLIGHT"
```

| # | Do | Expect | Result |
|---|---|---|---|
| 3.1 | **Leave the cable in**, connect `monitor` (it gets no replies while a USB tool has the link: close it), `s` | red blink; `START refused: a preflight check fails: USB` | |
| 3.2 | Run loop. Motors spin up in TAKEOFF (no propellers, so they run fast). Press SPACE. Three times, rebooting each time | motors stop at once, FAULT | |
| 3.3 | Same, press `l`. Three times | LAND; the drone is on the floor, so motors stop within about 0.3 s; DONE | |
| 3.4 | Same, touch nothing | takeoff timeout after 5.7 s, motors stop, DONE | |
| 3.5 | After DONE: download the log over Bluetooth, check, plot | as any run | |
| 3.6 | Without reconnecting or switching off: wait for IDLE, `s` (motors spin up), `l`; then again, then SPACE | DONE → IDLE → accepted → LAND → DONE → IDLE → accepted → FAULT. Then `s`: refused (FAULT) until switched off and on | |

**Gate:** 3/3 emergency stops stop the motors within a fraction of a second,
3/3 landings end in DONE, nothing ends in FAULT except the emergency stops.
**Only now fit the propellers.**

## Stage 4 – First flight: low, far from the wall, no forward motion

Propellers on. Battery at least 4.0 V at rest. Area: flat hard matte wall on
the left; soft barriers (sheet or net over chairs, cushions) on the other
three sides at least 0.5 m away; about 2.0 m wide and 1.5 m long; textured rug
or blanket on the floor; nothing overhead lower than the takeoff height +
0.5 m (1.1 m here, 1.3 m from Stage 5 on). Stand outside
it, inside the range measured in 2.4.

```sh
$PY tools/ahover_usb.py set insp.cruise=0 insp.missionS=5 insp.wBuf=0.8 insp.tkoffH=0.6 insp.fDMin=0.15 insp.fBuf=0.20
```

Place it 1.5 m from the wall. Expected: climb to 0.6 m, A9 ok, drift toward
the wall to about 1.0 m while sinking to about 0.35 m, hold, land after 5 s.

**Gate:** that sequence; reason "mission time limit"; no RETREAT, no HOVER;
check exits 0. From the report, note: largest yaw, G6 misses, largest data
age, lowest battery voltage, lowest flow quality.

## Stage 5 – The contract's own distances, still no forward motion

Switch the drone off and on: that restores the defaults (`wBuf` 0.3, `tkoffH`
0.8, `fDMin` 0.2, `fBuf` 0.3, `missionS` 10). Confirm with `ahover_usb.py
show`. Start 1.2 m from the wall. It approaches to 0.5 m
from the wall and holds 0.5 m above the floor.

**Gate:** three flights in a row with smallest sensed margins ≥ about 0.45 m
and no RETREAT. Then once each: `l` in mid-flight; clipboard above. Measure
the true wall distance at the hold with a tape or a camera: this is the
first data for the two things the log cannot show (sensor accuracy, clearance
on the true distance). Judge the accuracy over the hold, e.g.
`$PY tools/insp_sensor_accuracy.py wall flights/s5a.csv=0.52 --from 6 --to 9`
(the taped distance, and the seconds of the hold from the plot).

## Stage 6 – Along the wall

`insp.cruise=0.2 insp.endX=1.5`, then `0.3` / `3.0`, then the simulation's
`0.5` with as much wall as you have. The corridor must be clear for `endX` +
0.5 m + (0.30 m + 0.8 s × cruise) ahead of the start. Walk with the drone so
the Mac stays in range.

**Gate:** GOVERNED → DONE → LAND; verdict PASS, or ASSUMPTION VIOLATED with
each inconclusive step explained from the report. Compare the logged `x` at
DONE with the tape.

## Stage 7 – Wind

Fan on, anemometer on the drone's line, starting low and stepping up. This is
a measurement, not a pass/fail stage: for each fan setting file the run and
note the wind speed, the smallest margins, the G6 misses and whether RETREAT
was entered. Watch the tilt, the height and the ceiling after the drone leaves
the jet.

This is also where contract W (README 4.3) gets its numbers; until then its
ratings are 0.5 m/s, the still air flown so far. README 4.4 has the physics:
a steady wind beyond about 6 to 7 m/s cannot be held at the firmware's 20°
lean limit, a downdraft beyond about 1 m/s leaves little thrust spare, and in
the first fan flight (about 2 m/s) gusts already tipped the drone to 12°.
Step the fan up from about 1 m/s, 0.5 m/s at a time.

1. Measure along, across and vertical at the flight line, at 0.5 m height, and
   judge the log with it:
   `python3 tools/insp_check_flight.py f1.csv --wind ALONG,CROSS,VERT`
   (or declare it before the flight: `insp.windCross`, `INSP_WIND_CROSS=`).
2. Note the `AW` lean and the `G6w` and `GP` values the checker prints, and
   from the plot's Thrust panel whether the thrust made fell below the thrust
   asked for (`motors_saturated` > 0 in the CSV). Take off on a full battery:
   below about 3.0 V under load the motors cannot reach full thrust, and a
   sink in the jet is then the battery's, not the wind's. For the forces and
   the wind they imply: `python3 tools/insp_wind_forces.py f1.csv`; its wind
   estimate against the anemometer pins down the drag model (README 4.4).
3. A rating is the largest wind measured at which G6w and GP held and the
   margins stayed above 0.25 m, in every one of several flights. Change
   `AHOVER_WIND_RATED_*` in `src/ahover_config.h` to it, and
   `AHOVER_WIND_LEAN_MAX_DEG` to the lean seen there.
4. Above the rating nothing is claimed: such flights test containment in
   unknown conditions. Keep away from the drone.

## Record sheet

One row per run. The verdict and reason come from the checker; the last
column is anything the tools cannot know.

| Run | Date | Image | Parameters changed | Modes seen | Reason | Verdict | Min wall / floor (m) | Inconclusive W / F | Outliers W / F | latMax (ms) | G6 misses W / F | Notes (wind, tape measurements, surprises) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| s2a | | bench | – | | | | | | | | | |
| | | | | | | | | | | | | |

## What this procedure does and does not establish

Established if every gate passes: the simulation's controller (with the A9
change, README section 2) runs on the drone at 10 Hz on real sensor data;
every mode and every safety response is reached and logged; the governor and
clearance guarantees hold **on the sensed margins**; the readings are
consistent with 5 % accuracy and the decisions are on time (G1c/G2c, GL); the
assumptions are detected when they fail.

Not established by the log alone, because the drone has no ground truth:
sensor accuracy against the true distance (EA1, the 5 %), the drivers' own
measurement delay (AL1), clearance on the true distance (the real meaning of
G9), the true tracking error (G6), and the wind assumption. Stages 1, 5 and 7
collect the tape, camera and anemometer measurements that stand in for them;
`insp_sensor_accuracy.py` judges the tape measurements.

## If something is not as expected

| What you see | Likely cause | Do |
|---|---|---|
| `scan` finds nothing | Bluetooth permission for the terminal app not granted; drone off; a phone is connected to it | System Settings → Privacy & Security → Bluetooth; one central at a time |
| `status` gets no reply | the cable is in and a USB tool is connected, or the old hover firmware is flashed | unplug; `ahover_usb.py show` |
| `ahover_usb.py`: "no ahover parameters" | not this firmware | flash `cf2_insp_bench.bin` |
| red LED blinking once a second in IDLE; `s` refused with a check name | a start check fails | `monitor` names it; `USB` just means the cable is still in |
| `START refused: the drone's status changed since it was read` | the drone re-entered IDLE (end of a run, an abort, a reboot) after the status on screen | press `s` again |
| `START refused: the drone is not waiting for a start` | it is not in IDLE: still in the countdown or flying, or DONE (wait about 2 s), or FAULT (switch off and on) | wait for IDLE |
| `START: no answer from the drone` | Bluetooth replies lost, or a backlog of console text | watch the status line; press `s` again only if it still shows IDLE |
| `parameters INCONSISTENT` | the `insp.*` values contradict each other | the message says which; the firmware will not start |
| REFUSED, reason A9 | started closer to the wall than 0.5 m (the standoff), or did not reach the takeoff height | place it farther out |
| `Kalman estimator did not converge` | the console line `NOT CONVERGED: ...` (in `insp_console_<time>.txt`) names the cause | `too few optical flow measurements fused` with `motion 0x30`: the flow sensor sees no motion on this floor; try a matte, textured, well lit surface, clean the lens. `... ToF ...`: the downward ranger. `reset again`: look for `State out of bounds`. Do not raise the threshold |
| landing, reason G1c/G2c (accuracy) | the wall or floor readings jumped faster than the drone can move: a glossy, soft or uneven surface, an edge or object in the beam | Stage 1.1 / 1.5 on that surface; the plot's accuracy lane shows when |
| landing, reason GL (latency) | the flight task took more than 50 ms from the snapshot to its decision, or a new reading was more than 150 ms old | `insp.latMax`, `console`; look for anything loading the CPU |
| HOVER right after takeoff | the wall reading is invalid: wall not parallel (yaw > 20°), beyond 1.9 m, soft or glossy | check Stage 1.1–1.3 on that wall |
| log download refused | the drone is still flying or landing | wait for DONE |
| "log changed during download" | a new run started meanwhile | download again |
| FAULT (red fast blink) | emergency stop, or a platform fault | `console` shows why; switch off and on |
