/**
 * ahover_config.h - Compile-time configuration of the platform layer.
 *
 * Out-of-tree apps cannot add their own Kconfig symbols (the firmware's root
 * Kconfig only sources app_api/Kconfig), so app tunables live here as plain
 * defines. The mission defaults can be overridden from the command line, e.g.
 * `make INSP_CRUISE=0.3` (see ../Makefile and Kbuild), and everything that
 * matters for a flight can also be changed at runtime through the "insp" and
 * "ahover" parameter groups.
 *
 * The control law and the core's contract constants are NOT here: they are
 * the core's insp_default_params() (src/inspection/inspection_drone_reallife.c),
 * adjusted by the "insp" parameters in ahover_hal.c. Only the constants of the
 * platform's own contracts (sensor accuracy, latency) are, below.
 *
 * This header is included by the host unit tests, so it must not include any
 * firmware headers.
 */
#pragma once

/* ------------------------------------------------------------------------ */
/* Build mode                                                                */
/* ------------------------------------------------------------------------ */

/* Set to 1 by src/Kbuild only for `make AHOVER_FLIGHT=1`. A bench image links
 * ahover_actuator_bench.c, which never sends a setpoint and never arms the
 * supervisor. */
#ifndef AHOVER_FLIGHT_BUILD
#define AHOVER_FLIGHT_BUILD 0
#endif

/* ------------------------------------------------------------------------ */
/* Mission defaults (runtime params: insp.cruise, insp.endX, insp.missionS)  */
/* ------------------------------------------------------------------------ */

/* The simulation flew 9 m at 0.5 m/s. The defaults here are deliberately
 * smaller: with cruise = 0 a flight is "take off, check A9, let both governors
 * settle on the standoff, land after missionS". Raise them step by step
 * (README, staged test procedure). */
#ifdef AHOVER_CFG_CRUISE_MPS
#define AHOVER_DEFAULT_CRUISE_MPS ((float)(AHOVER_CFG_CRUISE_MPS))
#else
#define AHOVER_DEFAULT_CRUISE_MPS 0.0f
#endif

#ifdef AHOVER_CFG_END_X_M
#define AHOVER_DEFAULT_END_X_M ((float)(AHOVER_CFG_END_X_M))
#else
#define AHOVER_DEFAULT_END_X_M 2.0f
#endif

#ifdef AHOVER_CFG_MISSION_S
#define AHOVER_DEFAULT_MISSION_S ((float)(AHOVER_CFG_MISSION_S))
#else
#define AHOVER_DEFAULT_MISSION_S 10.0f
#endif

/* Wall standoff held by the governor (insp.wDMin + insp.wBuf). Not set: the
 * core's own default, 0.5 m. Only the buffer grows; d_min stays as it is. */
#ifdef AHOVER_CFG_WALL_M
#define AHOVER_DEFAULT_WALL_BUF_M(dMin, buffer) ((float)(AHOVER_CFG_WALL_M) - (dMin))
#else
#define AHOVER_DEFAULT_WALL_BUF_M(dMin, buffer) (buffer)
#endif

/* Time the core's DONE mode (position hold at the end of the wall) is kept
 * before the platform asks for the landing. */
#define AHOVER_DEFAULT_DONE_HOLD_S 2.0f

/* Hard bounds. The parameter set is latched (and clamped to these) when the
 * preflight sequence starts; param changes during a flight have no effect. */
#define AHOVER_HEIGHT_MIN_M   0.30f
#define AHOVER_HEIGHT_MAX_M   1.50f
#define AHOVER_MISSION_MIN_S  1.0f
#define AHOVER_MISSION_MAX_S  50.0f
#define AHOVER_RATE_MIN_MPS   0.10f
#define AHOVER_RATE_MAX_MPS   0.50f
#define AHOVER_CRUISE_MAX_MPS 0.60f
#define AHOVER_END_X_MIN_M    0.20f
#define AHOVER_END_X_MAX_M    10.0f
#define AHOVER_DONE_HOLD_MAX_S 10.0f

/* ------------------------------------------------------------------------ */
/* Tasks and timing                                                          */
/* ------------------------------------------------------------------------ */

/* One cycle = one sensor sample = one core step. The core's step period T is
 * 0.1 s (the Multi-ranger's rate, and the contracts' time step); its step
 * counters (invalid steps before HOVER, touchdown confirmation) assume it. */
#define AHOVER_SAMPLE_HZ               10
#define AHOVER_SAMPLE_PERIOD_MS        (1000 / AHOVER_SAMPLE_HZ)
/* The flight task runs when the sensor task publishes a sample. If none
 * arrives it still runs after this long, so stale data is acted upon. */
#define AHOVER_SAMPLE_WAIT_MS          150

#define AHOVER_FLIGHT_TASK_PRI         2      /* same as Kalman               */
#define AHOVER_SENSOR_TASK_PRI         2
#define AHOVER_FLIGHT_TASK_STACK       800    /* words (3.2 kB) */
#define AHOVER_SENSOR_TASK_STACK       400    /* words (1.6 kB) */

#define AHOVER_INIT_TIMEOUT_MS         20000  /* calibration etc. -> FAULT     */
#define AHOVER_INIT_CONVERGE_MS        10000  /* boot convergence, non-fatal   */
#define AHOVER_COUNTDOWN_MS            5000   /* operator steps back           */
#define AHOVER_EST_RESET_SETTLE_MS     300
#define AHOVER_EST_RESET_TIMEOUT_MS    1000   /* kalman.nReset must have moved  */
#define AHOVER_CONVERGE_TIMEOUT_MS     10000
#define AHOVER_ARM_TIMEOUT_MS          2000
#define AHOVER_PREFLIGHT_TIMEOUT_MS    25000  /* whole PREFLIGHT state         */
#define AHOVER_TAKEOFF_MARGIN_MS       3000   /* on top of height/ascent rate  */
/* The core stops the motors itself on touchdown (ranger), or without the
 * ranger after its land_max_time plus a still period. If it has not done so
 * this long after that, the platform stops them. */
#define AHOVER_LAND_BACKSTOP_MARGIN_MS 5000
#define AHOVER_TOUCHDOWN_TIMEOUT_MS    6000   /* supervisor "not flying" wait  */
#define AHOVER_MAX_AIRBORNE_MS         60000  /* hard bound before landing     */
#define AHOVER_RECORD_TAIL_MS          2000   /* keep logging after DONE/FAULT */
#define AHOVER_CANCEL_COVER_MS         200    /* hand over top cancels preflight */
/* After the sensed clearance guarantee (G9) broke, the core's RETREAT is left
 * to finish for at most this long before the platform lands. */
#define AHOVER_CLEARANCE_RETREAT_MAX_MS 3000

/* ------------------------------------------------------------------------ */
/* Hand over the Multi-ranger's upward sensor. COVER/CLEAR classify it: a     */
/* covered sensor cancels the start countdown. Missions are started over     */
/* Bluetooth (ahover_start.h); the gesture timings below only serve the      */
/* gesture state machine (ahover_trigger.c), kept and unit-tested, unused.   */
/* ------------------------------------------------------------------------ */

#define AHOVER_GESTURE_COVER_MM        200    /* "covered": valid and closer    */
#define AHOVER_GESTURE_CLEAR_MM        500    /* "clear": no target or farther  */
#define AHOVER_GESTURE_HOLD_MS         1000   /* cover at least this long ...   */
#define AHOVER_GESTURE_HOLD_MAX_MS     3000   /* ... but not longer than this   */
#define AHOVER_GESTURE_RELEASE_MS      300    /* stable clear after removal     */
#define AHOVER_GESTURE_RELEASE_WIN_MS  2000   /* removal must finish within     */
#define AHOVER_GESTURE_LOCKOUT_MS      1000   /* clear needed to leave lockout  */

/* ------------------------------------------------------------------------ */
/* Estimator convergence (same criterion as cflib's reset_estimator)         */
/* ------------------------------------------------------------------------ */

#define AHOVER_CONVERGE_SAMPLES        20     /* window of Kalman variances    */
#define AHOVER_CONVERGE_SPACING_MS     100    /* one per sensor sample         */
/* Sample times jitter by a tick or two around the 100 ms period. Without a
 * tolerance a sample 99 ms after the last one was dropped, and the window
 * took up to twice as long to fill. */
#define AHOVER_CONVERGE_JITTER_MS      10
/* The window must also really span this long, whatever the jitter, so that the
 * tolerance cannot shorten the observation. */
#define AHOVER_CONVERGE_WINDOW_MS      ((AHOVER_CONVERGE_SAMPLES - 1) * AHOVER_CONVERGE_SPACING_MS)
#define AHOVER_CONVERGE_SPREAD         0.001f /* max - min of varPX/PY/PZ      */

/* Diagnostics only, these decide nothing: below these rates a failed
 * convergence is attributed to the filter not being fed. Healthy: flow up to
 * 100/s, ToF about 40/s. test/test_kalman.c runs the real filter at such rates. */
#define AHOVER_CONVERGE_FLOW_MIN_HZ    10
#define AHOVER_CONVERGE_TOF_MIN_HZ     5
/* On the floor the flow sensor is out of focus (2-3 cm; it is made for 8 cm
 * and more) and may see nothing, so the filter's horizontal velocity is not
 * observed although the drone plainly does not move. Between the preflight
 * reset and arming the app therefore gives the filter a zero-flow measurement
 * per sample, if param ahover.restAid is set and the drone IS at rest: motors
 * off, level, this close to the floor, and the raw gyro (not the estimate)
 * below this rate on every axis. The convergence criterion is unchanged. What
 * it no longer shows is that the flow sensor can see: that is A6's job once
 * airborne (lands below insp.qMin), and the console says so. */
#define AHOVER_REST_DOWN_MAX_MM        80
#define AHOVER_REST_GYRO_MAX_DPS       3.0f
/* The measurement as flowdeck_v1v2.c would send it for "0 pixels" */
#define AHOVER_REST_FLOW_DT_S          0.01f
#define AHOVER_REST_FLOW_STD_PX        2.0f
#define AHOVER_CONVERGE_REPORT_MS      2000   /* console report while waiting  */

/* ------------------------------------------------------------------------ */
/* Platform envelope (defaults; some are runtime params, see ahover_main.c)  */
/*                                                                           */
/* These bound the flight from outside the contracts. Conditions the         */
/* contracts own are deliberately absent, so that each has one owner:        */
/*   wall distance (left sensor)        wall channel: governor, RETREAT      */
/*   height above the floor             floor channel                        */
/*   battery voltage, flow quality      A6 (insp.vMin, insp.qMin)            */
/*   left / down reading lost or stale  A1/A2: HOVER, then LAND              */
/* ------------------------------------------------------------------------ */

/* Preflight */
/* Height from which takeoff judges the flow quality (A6, insp.qMin); after
 * takeoff it always is. make INSP_FLOW_FROM=0.25 for floors the sensor cannot
 * see from 0.1 m, where it only starts to come into focus. Until then the
 * drone climbs without knowing its sideways speed, so no higher than 0.3 m. */
#ifdef AHOVER_CFG_FLOW_FROM_M
#define AHOVER_FLOW_JUDGED_FROM_M      ((float)(AHOVER_CFG_FLOW_FROM_M))
#else
#define AHOVER_FLOW_JUDGED_FROM_M      0.1f
#endif
_Static_assert(AHOVER_FLOW_JUDGED_FROM_M >= 0.1f && AHOVER_FLOW_JUDGED_FROM_M <= 0.3f,
               "INSP_FLOW_FROM must be 0.1 to 0.3 m");
/* Consecutive 100 ms steps of low flow quality that land the drone. The
 * quality flickers with the motors running: log of 2026-12-12 14:59, above
 * 0.1 m: typically 50, but 4 of 26 samples at 18 to 24 (limit 30), never two in
 * a row. make INSP_FLOW_LOW_STEPS=5 rides out such dips; a sensor that really
 * cannot see still lands it, after 0.5 s. */
#ifndef AHOVER_FLOW_LOW_STEPS
#define AHOVER_FLOW_LOW_STEPS          1
#endif
_Static_assert(AHOVER_FLOW_LOW_STEPS >= 1 && AHOVER_FLOW_LOW_STEPS <= 5, "INSP_FLOW_LOW_STEPS must be 1 to 5");
/* make INSP_NO_BATTERY=1: the app ignores the battery altogether: no minimum
 * to start, no A6 voltage limit, no low-battery landing. The voltage is still
 * shown and logged. The flow quality half of A6 stays. For testing only: on a
 * weak battery the drone sinks or drops instead of landing. The firmware's own
 * cut-off (pm_stm32f4.c, under 3.0 V for 5 s) is not the app's and stays. */
#ifndef AHOVER_BATTERY_CHECKS
#define AHOVER_BATTERY_CHECKS          1
#endif
#define AHOVER_VBAT_TAKEOFF_MIN_V      3.80f  /* resting voltage                */
#define AHOVER_LEVEL_MAX_DEG           5.0f
#define AHOVER_GROUND_MAX_M            0.15f  /* down range when on the floor   */
#define AHOVER_CLEAR_UP_MARGIN_M       0.50f  /* up clearance above takeoff height */
#define AHOVER_ORIGIN_TOL_XY_M         0.10f  /* after estimator reset          */
#define AHOVER_ORIGIN_MIN_Z_M          (-0.10f)
#define AHOVER_ORIGIN_MAX_Z_M          0.15f

/* Preflight (all four sides) and in flight (front, back, right). Compared with
 * the raw reading, no error allowance: bench 2026-12-14 (HARDWARE_VALIDATION
 * 1.8) front 150-153 mm at 0.15 m, back 190-192 mm at 0.19 m, at most 2 %
 * long, i.e. at most 6 mm at 0.30 m. Inside AHOVER_CLEAR_RELEASE_MARGIN_M. */
#define AHOVER_CLEAR_HORIZ_M           0.30f
/* Forward motion is not governed by a contract: the only thing between the
 * drone and an end wall is this check. The front clearance grows with the
 * cruise speed by this much time of travel (data age + persistence + braking). */
#define AHOVER_FRONT_LOOKAHEAD_S       0.80f
/* Preflight hold: a blocked direction is released only after reading
 * >= clearance + margin (or no target) continuously for this long. */
#define AHOVER_CLEAR_HOLD_MS           1000
#define AHOVER_CLEAR_RELEASE_MARGIN_M  0.05f
/* Range diagnostics: a change larger than this between two consecutive valid
 * readings of one sensor counts as a "spike". */
#define AHOVER_RANGE_SPIKE_MM          100

/* In flight (each violation must persist for the given time) */
#define AHOVER_VBAT_PERSIST_MS         1000   /* power manager "low" state      */
/* Above the core's tilt assumption (theta_max, 35 deg), so the contract's own
 * response (readings invalid -> HOVER) comes first. The firmware's velocity
 * controller never commands more than 20 deg; this much means it lost control. */
#define AHOVER_TILT_MAX_DEG            40.0f
#define AHOVER_TILT_PERSIST_MS         300
#define AHOVER_CLEAR_UP_FLIGHT_M       0.30f  /* hand above = land              */
#define AHOVER_CLEAR_UP_PERSIST_MS     200
#define AHOVER_CLEAR_HORIZ_PERSIST_MS  150
/* The contracts only bound how close the drone gets, not how far it climbs,
 * and the firmware's vertical-speed integrator can reach full thrust. */
#define AHOVER_CEILING_MARGIN_M        0.30f  /* above the takeoff height       */
#define AHOVER_CEILING_PERSIST_MS      200
#define AHOVER_RANGE_MISMATCH_M        0.30f  /* z vs tilt-compensated ToF      */
#define AHOVER_RANGE_MISMATCH_PERSIST_MS 1000
/* Corridor box in the takeoff frame (x along the wall, y toward it). */
#define AHOVER_GEOFENCE_M              1.50f  /* sideways, either direction     */
#define AHOVER_GEOFENCE_BACK_M         0.50f  /* behind the takeoff point       */
#define AHOVER_GEOFENCE_AHEAD_M        0.50f  /* beyond endX                    */
#define AHOVER_GEOFENCE_PERSIST_MS     300
#define AHOVER_MAX_SPEED_XY_MPS        1.0f
#define AHOVER_MAX_SPEED_Z_MPS         1.0f
#define AHOVER_SPEED_PERSIST_MS        300
#define AHOVER_STALE_MS                500    /* sensor snapshot age            */
/* Side obstacles and frozen sensors are only checked above this height: near
 * the floor the side sensors can see the floor. */
#define AHOVER_MONITOR_MIN_HEIGHT_M    0.15f

/* Estimator health. Any Kalman reset restarts the height variance at 1.0 m^2
 * (stdDevInitialPosition_z = 1); with the ToF fused it is orders of magnitude
 * smaller. Runtime param ahover.varZMax; confirm on the bench (kalman.varZ). */
#define AHOVER_VARZ_MAX                0.01f  /* m^2 (sigma 0.1 m)              */
#define AHOVER_VARZ_PERSIST_MS         200
/* Position change between two samples may not exceed
 * margin + max speed * dt (a jump means the estimate was reset or diverged). */
#define AHOVER_JUMP_MARGIN_M           0.10f
/* A ToF reading never repeats exactly for long; identical values mean the
 * sensor stopped measuring. (A driver task that stopped publishing is caught
 * sooner by the core, through the update times.) Only checked in flight,
 * above min height. */
#define AHOVER_FROZEN_MS               1500

/* ------------------------------------------------------------------------ */
/* Platform contracts: sensor accuracy (1/2) and end-to-end latency (L)      */
/*                                                                           */
/* The core cannot evaluate these: it never sees ground truth, and it does   */
/* not know when the platform acquired its input or used its output.         */
/* ahover_contracts.c monitors their runtime guarantees on every flight      */
/* step, with the core monitors' semantics (judged on steps that start in    */
/* GOVERNED or RETREAT, latched on the first violation).                     */
/* ------------------------------------------------------------------------ */

/* Contracts 1/2, accuracy requirement on every valid range reading r of a
 * surface at true distance d:  |r - d| <= rho * d.  Needs ground truth, so it
 * is an assumption validated EXPERIMENTALLY (HARDWARE_VALIDATION Stages 1 and
 * 5, tools/insp_sensor_accuracy.py), not monitored onboard.
 * Was 5 %. Bench, 2026-12-14 (HARDWARE_VALIDATION 1.1/1.5, cm resolution):
 * wall 0.11 m at 0.10 m (~10 % long), floor 0.42 m at 0.39 m (6-9 % long).
 * Both sensors read long. Two points only: confirm at the standard distances. */
#define AHOVER_ACC_REL_ERR             0.10f
/* The core's absolute error bounds eps, set here so that the core stays
 * identical to the simulation's (its default is 0.05 m wall, 0.03 m floor).
 * Floor raised to cover the +3.4 cm measured at 0.39 m; wall measured +1 cm. */
#define AHOVER_EPS_WALL_M              0.05f
#define AHOVER_EPS_FLOOR_M             0.04f
/* Landing: a wall reading this much closer than at LAND start is a jump
 * (core default 0.06 m = 5 % of 0.5 m + 3 cm of movement): 10 % of 0.5 m + 3 cm. */
#define AHOVER_LAND_WALL_JUMP_M        0.08f
/* Runtime guarantee G1c/G2c (consistency): two readings that both meet the
 * requirement, taken dt apart, differ by at most
 *   rho/(1-rho) * (r1 + r2)  +  v * dt  +  slack
 * where v bounds the speed along the beam. v is the envelope's speed limit
 * (the platform lands above it), so it must be at least both of those. */
#define AHOVER_ACC_SPEED_MPS           1.0f
#define AHOVER_ACC_SLACK_M             0.01f  /* 1 mm quantisation, attitude estimate, timing */

/* Contract L, guarantee GL1: sensor data acquisition (the sensor task's
 * snapshot) to the controller's decision (the core's output for the step that
 * used it). Nominal: a few ms (the flight task is woken by the sample; one
 * core step takes < 1 ms, insp.stepUs). Half a sample period leaves room for
 * scheduling jitter and still catches a missed or stalled cycle, which the
 * failsafe (AHOVER_WATCHDOG_STALL_MS) only catches at 350 ms. */
#define AHOVER_LAT_PIPE_MAX_MS         50
/* Guarantee GL2: the driver's publication of a reading to the decision, for a
 * reading that is new at this step. A new reading was published after the
 * previous sample, so at most one sample period before this one; add GL1.
 * 150 ms stays inside the 2T = 200 ms data age the contracts' error budget
 * assumes (README section 7). */
#define AHOVER_LAT_E2E_MAX_MS          (AHOVER_SAMPLE_PERIOD_MS + AHOVER_LAT_PIPE_MAX_MS)

/* Contract W, wind (from the AirSim assurance case,
 * examples/contracts/drone_actuation.contract; mapping in README section 4.3).
 *
 * The wind of this flight, as measured by the OPERATOR: the drone has no wind
 * sensor. m/s; along the wall, toward the wall (+), vertical. */
#ifndef AHOVER_CFG_WIND_ALONG_MPS
#define AHOVER_CFG_WIND_ALONG_MPS      0.0
#endif
#ifndef AHOVER_CFG_WIND_CROSS_MPS
#define AHOVER_CFG_WIND_CROSS_MPS      0.0
#endif
#ifndef AHOVER_CFG_WIND_VERT_MPS
#define AHOVER_CFG_WIND_VERT_MPS       0.0
#endif
#define AHOVER_WIND_DECLARED_MAX_MPS   20.0f
/* Ratings: the wind up to which the guarantees below are claimed. The
 * simulated drone's were 6 m/s horizontal (VIO_WIND_LIMIT), 5 m/s cross and
 * 2 m/s vertical; they belong to a far heavier airframe. This drone has only
 * flown in still indoor air, so that is what is claimed: 0.5 m/s. Raise them
 * from the fan flights (HARDWARE_VALIDATION Stage 7), not by choice. */
#define AHOVER_WIND_RATED_HORIZ_MPS    0.5f
#define AHOVER_WIND_RATED_CROSS_MPS    0.5f
#define AHOVER_WIND_RATED_VERT_MPS     0.5f
/* Onboard evidence against the declared wind: the mean lean over a window. A
 * steady wind needs a steady lean. Largest in three flights without a fan: 2.5
 * deg. It cannot see light wind: a steady 4 deg is about 2 to 2.6 m/s (README 4.4). */
#define AHOVER_WIND_LEAN_MAX_DEG       4.0f
/* Guarantees, in m/s over a window (the AirSim contract's track_err_*, stated
 * there per step: the rangers do not resolve one 0.1 s step).
 *   OVER   closer to a surface than commanded. Safety rests on this one:
 *          buffer > eps + OVER/alpha (AHOVER_CFG_WIND). Flown: 0.07 at most.
 *   SHORT  less progress than commanded. Flown: 0.18 at most. */
#define AHOVER_WIND_TRACK_OVER_MPS     0.15f
#define AHOVER_WIND_TRACK_SHORT_MPS    0.25f
#define AHOVER_WIND_WINDOW_STEPS       10
/* Position estimate against the rangers since governed flight began, m (the
 * AirSim contract's EPS). Flown: 0.23 at most. */
#define AHOVER_WIND_POS_ERR_M          0.30f

/* ------------------------------------------------------------------------ */
/* Firmware velocity controller tuning (written once at start-up)            */
/* ------------------------------------------------------------------------ */

/* The stock PID velocity gains are tuned for a 29 g drone in still air. In
 * the 12 Dec fan flight the drone made no headway for 1.8 s against ~2 m/s
 * (vxKi 1 leans into a steady push only over seconds) and sank 0.6 m after
 * the jet's lift unwound the vertical integrator, which was carrying the gap
 * between thrustBase and the real hover thrust.
 * These act below the contracts: G6w and the other guarantees are checked on
 * the movement the drone actually makes, so no contract bound changes.
 * Firmware defaults in brackets; set a value back to its default to undo one
 * change. Tune one at a time, still air first, then the fan. */
#ifndef AHOVER_TUNE_CONTROLLER
#define AHOVER_TUNE_CONTROLLER         1
#endif
/* Hover thrust at 32.5 g: 0.0797 N per motor / THRUST_MAX 0.12 N * 65535. */
#define AHOVER_TUNE_THRUST_BASE        43500   /* [36000] posCtlPid.thrustBase */
#define AHOVER_TUNE_VXY_KP             30.0f   /* [25] velCtlPid.vxKp, vyKp    */
#define AHOVER_TUNE_VXY_KI             3.0f    /* [1]  velCtlPid.vxKi, vyKi    */
#define AHOVER_TUNE_VZ_KI              20.0f   /* [15] velCtlPid.vzKi          */
/* Yaw: a side jet twisted the drone past the A1 limit (20 deg) with no motor
 * saturated, so stiffer yaw loops use torque that was left unused. */
#define AHOVER_TUNE_YAW_KP             10.0f   /* [6]   pid_attitude.yaw_kp    */
#define AHOVER_TUNE_YAW_RATE_KP        160.0f  /* [120] pid_rate.yaw_kp        */

/* ------------------------------------------------------------------------ */
/* Setpoint limits, external control and failsafe                            */
/* ------------------------------------------------------------------------ */

/* Last check before a setpoint leaves the app. Wider than anything the core
 * can ask for with parameters inside their bounds, so these never shape the
 * control law: they only stop a corrupted or non-finite command. */
#define AHOVER_CMD_MAX_VX_MPS          1.0f
#define AHOVER_CMD_MAX_VY_MPS          0.6f
#define AHOVER_CMD_MAX_VZ_MPS          0.6f
#define AHOVER_CMD_MAX_YAW_DPS         90.0f

/* On the ground and disarmed, a commander priority left raised by an earlier
 * client (e.g. a gamepad in cfclient) is released once its last setpoint is
 * older than this. */
#define AHOVER_EXTERNAL_STALE_MS       2000

/* Independent failsafe in the sensor task: if the flight task stops running
 * while airborne, the sensor task descends and stops the motors itself. Must
 * act before the supervisor's 500 ms commander watchdog levels the drone. */
#define AHOVER_WATCHDOG_STALL_MS       350
#define AHOVER_FAILSAFE_CUTOFF_MM      60     /* down range that counts as landed */
#define AHOVER_FAILSAFE_DOWN_SAMPLES   3      /* consecutive, like the core      */
#define AHOVER_FAILSAFE_MARGIN_MS      3000   /* on top of ceiling / descent rate */

/* ------------------------------------------------------------------------ */
/* Command link (app channel over Bluetooth LE or USB)                       */
/* ------------------------------------------------------------------------ */

#define AHOVER_LINK_TASK_PRI           1
#define AHOVER_LINK_TASK_STACK         300    /* words */

/* Bluetooth start command (ahover_start.h). A START the flight task has not
 * decided within this long of its arrival is refused, never acted on late. */
#define AHOVER_START_MAX_AGE_MS        500
/* The link task waits this long for the flight task's decision before it
 * replies; one more cycle than the maximum age, so that it is always a final
 * answer unless the flight task has stopped. */
#define AHOVER_START_REPLY_WAIT_MS     (AHOVER_START_MAX_AGE_MS + AHOVER_SAMPLE_WAIT_MS)

/* ------------------------------------------------------------------------ */
/* Onboard log buffer                                                        */
/* ------------------------------------------------------------------------ */

/* 72 bytes per record (60 up to log version 4, before thrust), one record
 * per core step (10 Hz). The ring is split over two static arrays so it can
 * use the spare core-coupled RAM (CCM) first.
 * Measured on this firmware (cf2, 2026.08+107) without the buffer:
 *   main RAM about 20 kB free, CCM 9.5 kB free.
 * Defaults: 130 records in CCM (9.4 kB) + 200 in main RAM (14.4 kB)
 *   = 330 records = 33 s (the longest session so far: 31 s). The flight image
 *   built with these (2026-12-15) leaves about 3.7 kB of main RAM and 150 B
 *   of CCM free; the interrupt stack lives in that main-RAM rest (the startup
 *   plans 1 kB for it), so do not grow the RAM segment much further. When full, the oldest records are overwritten, so
 *   the end of a flight is always kept; the parameters the flight used are
 *   stored once, next to the header. The build fails at link time if a
 *   segment does not fit. */
#ifndef AHOVER_LOG_CCM_RECORDS
#define AHOVER_LOG_CCM_RECORDS         130
#endif
#ifndef AHOVER_LOG_RAM_RECORDS
#define AHOVER_LOG_RAM_RECORDS         200
#endif
#define AHOVER_LOG_CAPACITY            (AHOVER_LOG_CCM_RECORDS + AHOVER_LOG_RAM_RECORDS)
