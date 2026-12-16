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
#define AHOVER_CONVERGE_SPACING_MS     100    /* -> >= 2 s window              */
#define AHOVER_CONVERGE_SPREAD         0.001f /* max - min of varPX/PY/PZ      */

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
#define AHOVER_VBAT_TAKEOFF_MIN_V      3.80f  /* resting voltage                */
#define AHOVER_LEVEL_MAX_DEG           5.0f
#define AHOVER_GROUND_MAX_M            0.15f  /* down range when on the floor   */
#define AHOVER_CLEAR_UP_MARGIN_M       0.50f  /* up clearance above takeoff height */
#define AHOVER_ORIGIN_TOL_XY_M         0.10f  /* after estimator reset          */
#define AHOVER_ORIGIN_MIN_Z_M          (-0.10f)
#define AHOVER_ORIGIN_MAX_Z_M          0.15f

/* Preflight (all four sides) and in flight (front, back, right) */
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
 * 5, tools/insp_sensor_accuracy.py), not monitored onboard. */
#define AHOVER_ACC_REL_ERR             0.05f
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

/* ------------------------------------------------------------------------ */
/* Supervisory submode of GOVERNED (README section 4.3)                      */
/* ------------------------------------------------------------------------ */

/* Distance of the supervisory thresholds from the contracts' own: a minimum is
 * supervised at 1.20 x its bound, a maximum at 0.80 x. The contracts and their
 * bounds are not changed. */
#define AHOVER_SUP_MARGIN              0.20f
/* Consecutive core steps (10 Hz) with nothing near a bound before NORMAL. */
#define AHOVER_SUP_CLEAR_STEPS         20
/* Forward speed in SUPERVISORY, as a fraction of insp.cruise (insp.supSpeed).
 * Not 0: a drone that stops can stay in the gust that troubles it. */
#define AHOVER_DEFAULT_SUP_SPEED       0.5f
#define AHOVER_SUP_SPEED_MIN           0.1f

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

/* 62 bytes per record, one record per core step (10 Hz). The ring is split
 * over two static arrays so it can use the spare core-coupled RAM (CCM) first.
 * Measured on this firmware (cf2, 2026.08+107) without the buffer:
 *   main RAM about 20 kB free, CCM 9.5 kB free.
 * Defaults: 150 records in CCM (9.0 kB) + 200 in main RAM (12.0 kB)
 *   = 350 records = 35 s. When full, the oldest records are overwritten, so
 *   the end of a flight is always kept; the parameters the flight used are
 *   stored once, next to the header. The build fails at link time if a
 *   segment does not fit. */
#ifndef AHOVER_LOG_CCM_RECORDS
#define AHOVER_LOG_CCM_RECORDS         150
#endif
#ifndef AHOVER_LOG_RAM_RECORDS
#define AHOVER_LOG_RAM_RECORDS         200
#endif
#define AHOVER_LOG_CAPACITY            (AHOVER_LOG_CCM_RECORDS + AHOVER_LOG_RAM_RECORDS)
