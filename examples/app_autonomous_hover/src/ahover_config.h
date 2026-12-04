/**
 * ahover_config.h - Compile-time configuration of the autonomous hover app.
 *
 * Out-of-tree apps cannot add their own Kconfig symbols (the firmware's root
 * Kconfig only sources app_api/Kconfig), so app tunables live here as plain
 * defines. The most important ones can be overridden from the command line,
 * e.g. `make AHOVER_HEIGHT=1.0` (see ../Makefile and Kbuild), and the flight
 * profile can also be changed at runtime through the "ahover" parameter group.
 *
 * This header is included by the host unit tests, so it must not include any
 * firmware headers.
 */
#pragma once

/* ------------------------------------------------------------------------ */
/* Build mode                                                                */
/* ------------------------------------------------------------------------ */

/* Set to 1 by src/Kbuild only for `make AHOVER_FLIGHT=1`. A bench image links
 * ahover_actuator_bench.c, which never calls the high-level commander and
 * never arms the supervisor. */
#ifndef AHOVER_FLIGHT_BUILD
#define AHOVER_FLIGHT_BUILD 0
#endif

/* ------------------------------------------------------------------------ */
/* Flight profile defaults (runtime params: ahover.height, ...)              */
/* ------------------------------------------------------------------------ */

#ifdef AHOVER_CFG_HEIGHT_M
#define AHOVER_DEFAULT_HEIGHT_M ((float)(AHOVER_CFG_HEIGHT_M))
#else
/* First flights at 0.3 m. Raise to 1.0 m only after low hovers are verified. */
#define AHOVER_DEFAULT_HEIGHT_M 0.30f
#endif

#ifdef AHOVER_CFG_HOVER_S
#define AHOVER_DEFAULT_HOVER_S ((float)(AHOVER_CFG_HOVER_S))
#else
#define AHOVER_DEFAULT_HOVER_S 10.0f
#endif

#ifdef AHOVER_CFG_UP_MPS
#define AHOVER_DEFAULT_ASCENT_MPS ((float)(AHOVER_CFG_UP_MPS))
#else
#define AHOVER_DEFAULT_ASCENT_MPS 0.25f
#endif

#ifdef AHOVER_CFG_DOWN_MPS
#define AHOVER_DEFAULT_DESCENT_MPS ((float)(AHOVER_CFG_DOWN_MPS))
#else
#define AHOVER_DEFAULT_DESCENT_MPS 0.20f
#endif

#ifdef AHOVER_CFG_SAMPLE_HZ
#define AHOVER_DEFAULT_SAMPLE_HZ (AHOVER_CFG_SAMPLE_HZ)
#else
#define AHOVER_DEFAULT_SAMPLE_HZ 10
#endif

/* Hard bounds. A flight plan is latched (and clamped to these) when the
 * preflight sequence starts; param changes during a flight have no effect. */
#define AHOVER_HEIGHT_MIN_M   0.20f
#define AHOVER_HEIGHT_MAX_M   1.50f
#define AHOVER_HOVER_MIN_S    1.0f
#define AHOVER_HOVER_MAX_S    30.0f
#define AHOVER_RATE_MIN_MPS   0.10f
#define AHOVER_RATE_MAX_MPS   0.50f
/* Lower bound keeps the safety monitor responsive (it consumes these samples).
 * The Multi-ranger itself only updates at 10 Hz. */
#define AHOVER_SAMPLE_HZ_MIN  5
#define AHOVER_SAMPLE_HZ_MAX  50

/* ------------------------------------------------------------------------ */
/* Tasks and timing                                                          */
/* ------------------------------------------------------------------------ */

#define AHOVER_FLIGHT_LOOP_HZ          20
#define AHOVER_FLIGHT_TASK_PRI         2      /* same as Kalman / HL commander */
#define AHOVER_SENSOR_TASK_PRI         2
#define AHOVER_FLIGHT_TASK_STACK       600    /* words (2.4 kB) */
#define AHOVER_SENSOR_TASK_STACK       400    /* words (1.6 kB) */

#define AHOVER_INIT_TIMEOUT_MS         20000  /* calibration etc. -> FAULT     */
#define AHOVER_INIT_CONVERGE_MS        10000  /* boot convergence, non-fatal   */
#define AHOVER_COUNTDOWN_MS            5000   /* operator steps back           */
#define AHOVER_EST_RESET_SETTLE_MS     300
#define AHOVER_CONVERGE_TIMEOUT_MS     10000
#define AHOVER_ARM_TIMEOUT_MS          2000
#define AHOVER_PREFLIGHT_TIMEOUT_MS    25000  /* whole PREFLIGHT state         */
#define AHOVER_TAKEOFF_MARGIN_MS       3000   /* on top of height/ascent rate  */
#define AHOVER_TAKEOFF_REACHED_M       0.10f  /* |z - target| to enter HOVER   */
#define AHOVER_LAND_MARGIN_MS          5000   /* on top of height/descent rate */
#define AHOVER_TOUCHDOWN_TIMEOUT_MS    6000   /* supervisor "not flying" wait  */
#define AHOVER_MAX_AIRBORNE_MS         60000  /* hard bound before landing     */
#define AHOVER_RECORD_TAIL_MS          2000   /* keep logging after DONE/FAULT */
#define AHOVER_CANCEL_COVER_MS         200    /* hand over top cancels preflight */

/* ------------------------------------------------------------------------ */
/* Start gesture (hand over the Multi-ranger's upward sensor)                */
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
/* Safety limits (defaults; some are runtime params, see ahover_main.c)      */
/* ------------------------------------------------------------------------ */

/* Preflight */
#define AHOVER_VBAT_TAKEOFF_MIN_V      3.80f  /* resting voltage                */
#define AHOVER_LEVEL_MAX_DEG           5.0f
#define AHOVER_GROUND_MAX_M            0.15f  /* down range when on the floor   */
#define AHOVER_CLEAR_UP_MARGIN_M       0.50f  /* up clearance above target      */
#define AHOVER_ORIGIN_TOL_XY_M         0.10f  /* after estimator reset          */
#define AHOVER_ORIGIN_MIN_Z_M          (-0.10f)
#define AHOVER_ORIGIN_MAX_Z_M          0.15f

/* Preflight and in flight */
#define AHOVER_CLEAR_HORIZ_M           0.30f  /* front/back/left/right          */
/* Preflight hold: a blocked direction is released only after reading
 * >= clearance + margin (or no target) continuously for this long. */
#define AHOVER_CLEAR_HOLD_MS           1000
#define AHOVER_CLEAR_RELEASE_MARGIN_M  0.05f
/* Range diagnostics: a change larger than this between two consecutive valid
 * readings of one sensor counts as a "spike". */
#define AHOVER_RANGE_SPIKE_MM          100

/* In flight (each violation must persist for the given time) */
#define AHOVER_VBAT_LAND_V             3.30f  /* under load                     */
#define AHOVER_VBAT_PERSIST_MS         1000
#define AHOVER_TILT_MAX_DEG            20.0f
#define AHOVER_TILT_PERSIST_MS         300
#define AHOVER_CLEAR_UP_FLIGHT_M       0.30f  /* hand above = land              */
#define AHOVER_CLEAR_UP_PERSIST_MS     200
#define AHOVER_CLEAR_HORIZ_PERSIST_MS  150
#define AHOVER_ALT_BAND_M              0.15f  /* HOVER only                     */
#define AHOVER_ALT_PERSIST_MS          1000
#define AHOVER_CEILING_MARGIN_M        0.30f  /* above target height            */
#define AHOVER_CEILING_PERSIST_MS      200
#define AHOVER_RANGE_MISMATCH_M        0.30f  /* z vs tilt-compensated ToF      */
#define AHOVER_RANGE_MISMATCH_PERSIST_MS 1000
#define AHOVER_GEOFENCE_M              0.50f  /* from takeoff point             */
#define AHOVER_GEOFENCE_PERSIST_MS     300
#define AHOVER_MAX_SPEED_XY_MPS        1.0f
#define AHOVER_MAX_SPEED_Z_MPS         1.0f
#define AHOVER_SPEED_PERSIST_MS        300
#define AHOVER_DOWN_INVALID_PERSIST_MS 500
#define AHOVER_FLOW_SQUAL_MIN          5      /* 0 disables the check           */
#define AHOVER_FLOW_PERSIST_MS         2000
#define AHOVER_STALE_MS                500    /* sensor snapshot age            */
/* Horizontal clearance and flow quality are only checked above this height:
 * near the floor the side sensors can see the floor and the flow sensor is
 * out of focus. */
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
 * driver task stopped updating. Only checked in flight, above min height. */
#define AHOVER_FROZEN_MS               1500

/* ------------------------------------------------------------------------ */
/* External control and watchdog                                             */
/* ------------------------------------------------------------------------ */

/* On the ground and disarmed, a commander priority left raised by an earlier
 * client (e.g. a gamepad in cfclient) is released once its last setpoint is
 * older than this, so the high-level commander can be used again. */
#define AHOVER_EXTERNAL_STALE_MS       2000
/* Independent watchdog in the sensor task: if the flight task stops running
 * while airborne, it commands a landing itself. */
#define AHOVER_WATCHDOG_STALL_MS       500

/* ------------------------------------------------------------------------ */
/* Command link (app channel over Bluetooth LE or USB)                       */
/* ------------------------------------------------------------------------ */

#define AHOVER_LINK_TASK_PRI           1
#define AHOVER_LINK_TASK_STACK         300    /* words */

/* ------------------------------------------------------------------------ */
/* Onboard log buffer                                                        */
/* ------------------------------------------------------------------------ */

/* 44 bytes per record. The ring is split over two static arrays so it can use
 * the spare core-coupled RAM (CCM) first and only a modest part of main RAM.
 * Measured on this firmware (cf2, 2026.08+107) without the buffer:
 *   main RAM 22.7 kB free, CCM 9.6 kB free.
 * Defaults: 180 records in CCM (7.9 kB) + 120 in main RAM (5.3 kB)
 *   = 300 records = 30 s at 10 Hz, enough for a full 1 m flight
 *   (takeoff 4 s + hover 10 s + landing 5 s + touchdown/tail 4 s + preflight).
 * When full, the oldest records are overwritten. The build fails at link time
 * if a segment does not fit. */
#ifndef AHOVER_LOG_CCM_RECORDS
#define AHOVER_LOG_CCM_RECORDS         180
#endif
#ifndef AHOVER_LOG_RAM_RECORDS
#define AHOVER_LOG_RAM_RECORDS         120
#endif
#define AHOVER_LOG_CAPACITY            (AHOVER_LOG_CCM_RECORDS + AHOVER_LOG_RAM_RECORDS)
