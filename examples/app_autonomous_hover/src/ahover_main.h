/**
 * ahover_main.h - Runtime parameters and telemetry shared by the app modules.
 *
 * All four structs are defined in ahover_main.c and exposed through the
 * firmware's param/log system, so they can be inspected and changed in
 * cfclient (Parameters / Log configuration tabs) while USB is connected:
 *
 *   group "ahover"  platform: operator land, envelope limits, app status
 *                   (a mission is started over Bluetooth: ahover_start.h)
 *   group "insp"    InspectionDrone core: contract and mission parameters,
 *                   and the core's view of every step (mode, margins,
 *                   commands, monitor verdicts)
 */
#pragma once

#include <stdint.h>

#include "ahover_hal.h"

typedef struct {
  /* Operator */
  uint8_t land;          /* 1 = land now / cancel preflight. Self-clearing.   */

  /* Selected platform limits */
  float   vbatTakeoff;   /* V, minimum resting voltage to start */
  float   clearHoriz;    /* m, side clearance (all sides before takeoff;
                            front/back/right in flight)          */
  float   geofence;      /* m, max sideways drift from the takeoff point */
  float   varZMax;       /* m^2, max Kalman height variance     */

  uint8_t flightBuild;   /* read-only: 1 = flight image         */
  uint8_t testStall;     /* bench images only: 1 = stall the flight task
                            once for 1 s to test the watchdog   */
  uint8_t horizDiag;     /* bench images only: 1 = horizontal clearance is
                            diagnostic-only (reported, not enforced).
                            Ignored by flight images.             */
  uint8_t restAid;       /* 1 = before arming, tell the filter that a drone
                            at rest on the floor does not move  */
} ahoverParams_t;

typedef struct {
  uint8_t  state;        /* ahoverState_t                       */
  uint8_t  reason;       /* last abort / landing / fault reason */
  uint8_t  pfPhase;      /* preflight sub-phase                 */
  uint8_t  startToken;   /* current start token (ahover_start.h) */
  uint8_t  startReady;   /* 1 = IDLE and every start check passes */
  uint32_t pfFailed;     /* AHOVER_PF_* bits failing right now  */
  uint8_t  rangeValid;   /* snapshot range validity bits        */
  uint32_t samples;      /* sensor samples taken                */
  uint16_t snapAgeMs;    /* age of the snapshot the flight task used */
  uint16_t recCount;     /* records in the onboard buffer       */
  uint32_t airMs;        /* time since the first setpoint       */
  uint8_t  flags;        /* AHOVER_STATUS_EXTERNAL_SP / _ARMED / _HORIZ_ADVISORY */
  uint32_t pfAdvisory;   /* checks failing but not enforced (bench diagnostics) */
  uint8_t  horizRaw;     /* horizontal directions blocked in the latest sample */
  uint8_t  horizHeld;    /* ... with the preflight hold (what the check uses)   */
  uint8_t  clearCm;      /* horizontal clearance in use, cm                     */
  /* Estimator convergence, latest or last attempt */
  float    cvSpread[3];  /* spread of varPX/PY/PZ over the window, m^2/s^2      */
  uint8_t  cvCount;      /* samples in the window               */
  uint8_t  cvExtra;      /* resets nobody asked for             */
  uint16_t cvMs;         /* time since the filter was reset     */
  uint16_t cvFlow;       /* flow measurements fused since then  */
  uint16_t cvTof;        /* ToF measurements fused since then   */
} ahoverTelemetry_t;

/* The core's view of the latest step. In flight these are the values the
 * contracts were evaluated on; on the ground they come from the perception
 * preview (flags bit AHOVER_INSP_PREVIEW, mode 0xFF). */
typedef struct {
  uint8_t  mode;         /* insp_mode_t: 0 TAKEOFF 1 GOVERNED 2 HOVER 3 RETREAT
                            4 LAND 5 DONE 6 REFUSED; 0xFF = not flying */
  uint8_t  flags;        /* AHOVER_INSP_*                       */
  float    wallM;        /* margins, m                          */
  float    floorM;
  float    wallCmd;      /* governor commands, m/s (+ = closing) */
  float    floorCmd;
  float    vx, vy, vz;   /* body velocity setpoint sent, m/s    */
  float    x;            /* distance flown along the wall, m    */
  uint8_t  monW;         /* AHOVER_MONBIT_*, wall (1 = violated): the core's
                            monitors and the platform's contracts */
  uint8_t  monF;         /* ... floor                           */
  uint8_t  verdict;      /* ahoverVerdict_t of the last finished flight */
  uint8_t  cfgBits;      /* AHOVER_CFG_*: parameter problems    */
  uint16_t incW;         /* inconclusive (invalid-margin) steps under contract */
  uint16_t incF;
  uint16_t trkW;         /* G6 tracking-proxy misses            */
  uint16_t trkF;
  uint8_t  retreats;     /* times RETREAT / HOVER were entered  */
  uint8_t  hovers;
  uint16_t stepUs;       /* duration of the last core step, microseconds */
  uint16_t stepUsMax;    /* longest since boot                  */
  uint8_t  wallAgeMs;    /* age of the reading used at the step (255 = older) */
  uint8_t  floorAgeMs;
  float    minWallM;     /* smallest sensed margin under contract this flight */
  float    minFloorM;
  /* Platform contracts (ahover_contracts.h) */
  uint16_t accW;         /* G1c: wall readings inconsistent with 10 % accuracy (outliers), judged steps */
  uint16_t accF;         /* G2c: same, floor                    */
  uint16_t latMs;        /* acquisition -> decision of the latest step, ms (GL1) */
  uint16_t latMaxMs;     /* largest on a judged step this flight */
  uint16_t e2eMaxW;      /* publication -> decision of new wall readings, largest this flight, ms (GL2) */
  uint16_t e2eMaxF;      /* same, floor                         */
  uint8_t  windBits;     /* contract W, 1 = not met: bit 0 declared wind above a rating, 1 lean
                            contradicts it, 2 wall movement, 3 floor movement, 4 position estimate */
} ahoverInspTlm_t;

extern ahoverParams_t ahoverParams;
extern ahoverTelemetry_t ahoverTlm;
extern ahoverInspParams_t ahoverInspParams;
extern ahoverInspTlm_t ahoverInsp;
