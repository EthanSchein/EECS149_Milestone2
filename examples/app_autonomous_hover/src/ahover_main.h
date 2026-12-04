/**
 * ahover_main.h - Runtime parameters and telemetry shared by the app modules.
 *
 * Both structs are defined in ahover_main.c and exposed through the firmware's
 * param/log system as group "ahover", so they can be inspected and changed in
 * cfclient (Parameters / Log configuration tabs) while USB is connected.
 */
#pragma once

#include <stdint.h>

typedef struct {
  /* Start control */
  uint8_t enable;        /* 1 = accept the start gesture. Cleared at takeoff. */
  uint8_t land;          /* 1 = land now / cancel preflight. Self-clearing.   */

  /* Flight profile (latched and clamped when PREFLIGHT starts) */
  float   height;        /* m   */
  float   hoverTime;     /* s   */
  float   upRate;        /* m/s */
  float   downRate;      /* m/s */
  uint8_t sampleHz;      /* sensor acquisition rate, Hz */

  /* Selected safety limits */
  float   vbatTakeoff;   /* V, minimum resting voltage to start */
  float   vbatLand;      /* V, land when below (under load)     */
  float   clearHoriz;    /* m, front/back/left/right clearance  */
  float   geofence;      /* m, max drift from takeoff point     */
  uint8_t flowSqualMin;  /* 0 disables the flow quality check   */
  float   varZMax;       /* m^2, max Kalman height variance     */

  uint8_t flightBuild;   /* read-only: 1 = flight image         */
  uint8_t testStall;     /* bench images only: 1 = stall the flight task
                            once for 1 s to test the watchdog   */
  uint8_t horizDiag;     /* bench images only: 1 = horizontal clearance is
                            diagnostic-only (reported, not enforced).
                            Ignored by flight images.             */
} ahoverParams_t;

typedef struct {
  uint8_t  state;        /* ahoverState_t                       */
  uint8_t  reason;       /* last abort / landing / fault reason */
  uint8_t  pfPhase;      /* preflight sub-phase                 */
  uint8_t  trigger;      /* ahoverTrigPhase_t                   */
  uint32_t pfFailed;     /* AHOVER_PF_* bits failing right now  */
  uint8_t  rangeValid;   /* snapshot range validity bits        */
  uint32_t samples;      /* sensor samples taken                */
  uint16_t snapAgeMs;    /* age of the snapshot the flight task used */
  uint16_t recCount;     /* records in the onboard buffer       */
  uint32_t airMs;        /* time since takeoff command          */
  uint8_t  flags;        /* AHOVER_STATUS_EXTERNAL_SP / _ARMED / _HORIZ_ADVISORY */
  uint32_t pfAdvisory;   /* checks failing but not enforced (bench diagnostics) */
  uint8_t  horizRaw;     /* horizontal directions blocked in the latest sample */
  uint8_t  horizHeld;    /* ... with the preflight hold (what the check uses)   */
  uint8_t  clearCm;      /* horizontal clearance in use, cm                     */
} ahoverTelemetry_t;

extern ahoverParams_t ahoverParams;
extern ahoverTelemetry_t ahoverTlm;
