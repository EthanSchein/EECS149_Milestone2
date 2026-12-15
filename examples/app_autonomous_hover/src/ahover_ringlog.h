/**
 * ahover_ringlog.h - Fixed-size record ring and its read-only "memory image".
 *
 * The image is what a client sees when it reads the app's MEM_TYPE_APP memory
 * (see ahover_datalog.c and tools/ahover_download_log.py):
 *
 *   offset 0                : ahoverLogHeader_t (32 bytes)
 *   offset 32               : ahoverLogParams_t (176 bytes): the parameter set
 *                             the session flew with
 *   offset 208 + i*72       : ring slot i (raw ring order)
 *
 * header.headerSize is the offset of slot 0 (208), header.recordSize the size
 * of a slot (72; 60 up to version 4).
 *
 * The oldest record is in slot header.oldestIndex; header.count records are
 * valid, wrapping around at header.capacity. All fields are little-endian.
 *
 * Pure logic, host-testable. Locking is the caller's job.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define AHOVER_LOG_MAGIC   0x31564841u   /* "AHV1" as little-endian bytes */
/* Version 2: one record per core step, with the core's view of that step
 * (mode, margins, governor commands, the setpoint sent, monitor verdicts), so
 * a flight can be checked offline the way a simulation run is.
 * Version 3: the same records; monBits bits 6-7 carry the platform's sensor
 * accuracy and latency contracts, and the parameter block grew by their
 * bounds and A9's wall threshold (appended: a version 2 block is a prefix).
 * Version 4: the same records; the parameter block grew by contract W, the
 * declared wind and its bounds (a version 3 block is a prefix).
 * Version 5: the same parameters; each record grew by 12 bytes at its end:
 * the controller's thrust command and the four motor outputs (a version 4
 * record is a prefix). */
#define AHOVER_LOG_VERSION 5

/* ahoverRecord_t.thrustBits */
#define AHOVER_THRUST_CMD_VALID    0x01u  /* thrustCmd was read              */
#define AHOVER_THRUST_PWM_VALID    0x02u  /* motorPwm[] were read            */
#define AHOVER_THRUST_REQ_VALID    0x04u  /* the SAT bits below were read    */
#define AHOVER_THRUST_SAT_SHIFT    4      /* bit 4+i: motor i+1 asked for more
                                             than full PWM (battery or cap)  */

typedef struct __attribute__((packed)) {
  /* Platform */
  uint32_t timeMs;        /* ms since boot                                   */
  uint8_t  state;         /* ahoverState_t                                   */
  uint8_t  reason;        /* last ahoverReason_t                             */
  /* Core, as of the step taken with the sensor values below */
  uint8_t  inspMode;      /* insp_mode_t; 0xFF = core not flying             */
  uint8_t  inspFlags;     /* AHOVER_INSP_* (ahover_hal.h)                    */
  /* Sensors and estimate */
  uint16_t rangeMm[6];    /* front, back, left, right, up, down; raw mm,
                             32767 = no target                               */
  uint8_t  rangeValid;    /* bit i: rangeMm[i] valid                         */
  uint8_t  flowSqual;
  int16_t  posMm[3];      /* x, y, z  [mm]    INT16_MIN = not finite         */
  int16_t  velMmps[3];    /* vx, vy, vz [mm/s], world frame                  */
  int16_t  rpyCdeg[3];    /* roll, pitch, yaw [0.01 deg]                     */
  uint16_t vbatMv;
  /* Core */
  int16_t  marginMm[2];   /* wall, floor: tilt-corrected, median-filtered    */
  int16_t  govCmdMmps[2]; /* wall, floor: governor command (+ = closing)     */
  int16_t  outMmps[3];    /* body velocity setpoint sent: vx, vy, vz         */
  uint8_t  monBits[2];    /* wall, floor: AHOVER_MONBIT_* (1 = violated):
                             bits 0-5 the core's, 6-7 the platform's        */
  uint8_t  ageMs[2];      /* wall, floor: age of the reading used, ms
                             (255 = older)                                   */
  /* Thrust (version 5 on). With battery compensation (the firmware default)
   * thrustCmd / 65535 is the fraction of 4 * THRUST_MAX newtons the controller
   * asked for; motorPwm[i] / 65535 is the duty cycle motor i got, so its
   * voltage is that times the battery voltage. */
  uint16_t thrustCmd;     /* stabilizer.thrust, clamped to 0..65535          */
  uint16_t motorPwm[4];   /* motor.m1..m4                                    */
  uint8_t  thrustBits;    /* AHOVER_THRUST_*                                 */
  uint8_t  reserved;
} ahoverRecord_t;

/* The parameters latched for the session, so that a log can be checked
 * against the contracts without guessing which values were in force. One
 * float each, in this order; the tools read the names from here. */
#define AHOVER_LOG_PARAM_LIST(X) \
  X(T)                  /* s, core step period                       */ \
  X(CRUISE_SPEED)       /* m/s                                       */ \
  X(END_X)              /* m                                         */ \
  X(TAKEOFF_HEIGHT)     /* m                                         */ \
  X(TAKEOFF_RATE)       /* m/s                                       */ \
  X(LAND_RATE)          /* m/s                                       */ \
  X(MISSION_S)          /* s, platform                               */ \
  X(DONE_HOLD_S)        /* s, platform                               */ \
  X(ALPHA)              /* 1/s                                       */ \
  X(WALL_D_MIN)         /* m                                         */ \
  X(WALL_BUFFER)        /* m                                         */ \
  X(WALL_MAX_RATE)      /* m/s                                       */ \
  X(WALL_MAX_RETREAT)   /* m/s                                       */ \
  X(WALL_EPS)           /* m                                         */ \
  X(WALL_R_MAX_USED)    /* m                                         */ \
  X(FLOOR_D_MIN)        /* m                                         */ \
  X(FLOOR_BUFFER)       /* m                                         */ \
  X(FLOOR_MAX_RATE)     /* m/s                                       */ \
  X(FLOOR_MAX_RETREAT)  /* m/s                                       */ \
  X(FLOOR_EPS)          /* m                                         */ \
  X(FLOOR_R_MAX_USED)   /* m                                         */ \
  X(V_MIN)              /* V                                         */ \
  X(Q_MIN)              /* motion.squal                              */ \
  X(PSI_MAX)            /* rad                                       */ \
  X(THETA_MAX)          /* rad                                       */ \
  X(RETREAT_EXIT)       /* m                                         */ \
  X(TRACK_ERR)          /* m/s                                       */ \
  X(HOVER_TIMEOUT)      /* s                                         */ \
  X(A9_WALL)            /* m, A9 wall threshold (version 3 on)       */ \
  X(ACC_REL_ERR)        /* relative accuracy bound rho, contracts 1/2 */ \
  X(ACC_SPEED)          /* m/s, speed bound of the consistency check */ \
  X(ACC_SLACK)          /* m, slack of the consistency check          */ \
  X(LAT_PIPE_MAX)       /* s, GL1 acquisition -> decision bound       */ \
  X(LAT_E2E_MAX)        /* s, GL2 publication -> decision bound       */ \
  X(WIND_ALONG)         /* m/s, declared wind (version 4 on)          */ \
  X(WIND_CROSS)         /* m/s, + toward the wall                     */ \
  X(WIND_VERT)          /* m/s                                        */ \
  X(WIND_RATED_HORIZ)   /* m/s, contract W ratings                    */ \
  X(WIND_RATED_CROSS)   /* m/s                                        */ \
  X(WIND_RATED_VERT)    /* m/s                                        */ \
  X(WIND_LEAN_MAX)      /* deg                                        */ \
  X(WIND_TRACK_OVER)    /* m/s                                        */ \
  X(WIND_TRACK_SHORT)   /* m/s                                        */ \
  X(WIND_POS_ERR)       /* m                                          */

typedef enum {
#define AHOVER_X(name) AHOVER_LOG_PARAM_##name,
  AHOVER_LOG_PARAM_LIST(AHOVER_X)
#undef AHOVER_X
  AHOVER_LOG_PARAM_COUNT
} ahoverLogParamIdx_t;

/* Floats only: no padding, so no packing needed (and none wanted: the values
 * are written through ordinary float pointers). */
typedef struct {
  float v[AHOVER_LOG_PARAM_COUNT];
} ahoverLogParams_t;

typedef struct __attribute__((packed)) {
  uint32_t magic;
  uint8_t  version;
  uint8_t  headerSize;    /* offset of the first record: header + parameters */
  uint8_t  recordSize;
  uint8_t  flightBuild;   /* 1 = flight image, 0 = bench image               */
  uint16_t capacity;
  uint16_t count;
  uint16_t oldestIndex;
  uint16_t sampleHz;
  uint32_t totalWritten;  /* records pushed this session (incl. overwritten) */
  uint32_t sessionStartMs;
  uint8_t  recording;     /* 1: still recording, data may change              */
  uint8_t  finalState;
  uint8_t  finalReason;
  uint8_t  reserved[5];
} ahoverLogHeader_t;

_Static_assert(sizeof(ahoverRecord_t) == 72, "record layout is part of the download format");
_Static_assert(sizeof(ahoverLogHeader_t) == 32, "header layout is part of the download format");
_Static_assert(sizeof(ahoverLogParams_t) == 176, "parameter block layout is part of the download format");

/* Slots 0..n0-1 live in seg0, slots n0..n0+n1-1 in seg1. The two segments
 * allow the ring to span CCM and main RAM; clients only see slot numbers. */
typedef struct {
  ahoverRecord_t* seg0;
  uint16_t n0;
  ahoverRecord_t* seg1;
  uint16_t n1;
  uint16_t capacity;      /* n0 + n1 */
  uint16_t head;          /* next slot to write */
  uint16_t count;
  uint32_t total;
} ahoverRing_t;

typedef struct {
  uint8_t  flightBuild;
  uint8_t  recording;
  uint8_t  finalState;
  uint8_t  finalReason;
  uint16_t sampleHz;
  uint32_t sessionStartMs;
  ahoverLogParams_t params;
} ahoverLogMeta_t;

void     ahoverRingInit(ahoverRing_t* r, ahoverRecord_t* seg0, uint16_t n0,
                        ahoverRecord_t* seg1, uint16_t n1);
void     ahoverRingClear(ahoverRing_t* r);
void     ahoverRingPush(ahoverRing_t* r, const ahoverRecord_t* rec);
uint16_t ahoverRingOldestIndex(const ahoverRing_t* r);
uint32_t ahoverRingImageSize(const ahoverRing_t* r);
void     ahoverRingMakeHeader(const ahoverRing_t* r, const ahoverLogMeta_t* meta, ahoverLogHeader_t* h);

/** True if a read of @p len bytes at @p addr includes any byte of the record
 *  slots (as opposed to the header and the parameter block only). */
bool     ahoverRingTouchesRecords(const ahoverRing_t* r, uint32_t addr, uint32_t len);

/** Copy @p len bytes of the image starting at @p addr. False if out of range. */
bool     ahoverRingReadImage(const ahoverRing_t* r, const ahoverLogMeta_t* meta,
                             uint32_t addr, uint32_t len, uint8_t* out);
