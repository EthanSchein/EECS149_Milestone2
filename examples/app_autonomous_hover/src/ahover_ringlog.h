/**
 * ahover_ringlog.h - Fixed-size record ring and its read-only "memory image".
 *
 * The image is what a client sees when it reads the app's MEM_TYPE_APP memory
 * (see ahover_datalog.c and tools/ahover_download_log.py):
 *
 *   offset 0                : ahoverLogHeader_t (32 bytes)
 *   offset 32 + i*44        : ring slot i (raw ring order)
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
#define AHOVER_LOG_VERSION 1

typedef struct __attribute__((packed)) {
  uint32_t timeMs;        /* ms since boot                                   */
  uint8_t  state;         /* ahoverState_t                                   */
  uint8_t  reason;        /* last ahoverReason_t                             */
  uint16_t rangeMm[6];    /* front, back, left, right, up, down; raw mm,
                             32767 = no target                               */
  uint8_t  rangeValid;    /* bit i: rangeMm[i] valid                         */
  uint8_t  flowSqual;
  int16_t  flowDx;        /* raw pixels                                      */
  int16_t  flowDy;
  int16_t  posMm[3];      /* x, y, z  [mm]    INT16_MIN = not finite         */
  int16_t  velMmps[3];    /* vx, vy, vz [mm/s]                               */
  int16_t  rpyCdeg[3];    /* roll, pitch, yaw [0.01 deg]                     */
  uint16_t vbatMv;
} ahoverRecord_t;

typedef struct __attribute__((packed)) {
  uint32_t magic;
  uint8_t  version;
  uint8_t  headerSize;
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

_Static_assert(sizeof(ahoverRecord_t) == 44, "record layout is part of the download format");
_Static_assert(sizeof(ahoverLogHeader_t) == 32, "header layout is part of the download format");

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
} ahoverLogMeta_t;

void     ahoverRingInit(ahoverRing_t* r, ahoverRecord_t* seg0, uint16_t n0,
                        ahoverRecord_t* seg1, uint16_t n1);
void     ahoverRingClear(ahoverRing_t* r);
void     ahoverRingPush(ahoverRing_t* r, const ahoverRecord_t* rec);
uint16_t ahoverRingOldestIndex(const ahoverRing_t* r);
uint32_t ahoverRingImageSize(const ahoverRing_t* r);
void     ahoverRingMakeHeader(const ahoverRing_t* r, const ahoverLogMeta_t* meta, ahoverLogHeader_t* h);

/** Copy @p len bytes of the image starting at @p addr. False if out of range. */
bool     ahoverRingReadImage(const ahoverRing_t* r, const ahoverLogMeta_t* meta,
                             uint32_t addr, uint32_t len, uint8_t* out);
