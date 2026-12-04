/**
 * ahover_proto.h - Command protocol of the app channel (works over Bluetooth
 * LE and USB; no Crazyradio needed).
 *
 * Transport: CRTP port 13 (platform), channel 2 (app channel), i.e. CRTP
 * header byte 0xD2. Over Bluetooth the whole CRTP packet (header + payload,
 * max 20 bytes) is written to the nRF51's CRTP characteristic
 * 00000202-1c7f-4f9e-947b-43b7c00a9a08 and replies arrive as notifications
 * on the same characteristic. The STM32 only sends a reply when it receives a
 * packet, so clients poll with the CRTP null packet 0xFF.
 *
 *   request  : 'A' cmd [arg]                0x01 STATUS, 0x02 LAND, 0x03 RANGES,
 *                                           0x04 STATS <dir 0..5>, 0x05 STATS_RESET
 *   STATUS   : 'A' 0x81 + 17 bytes, see ahoverStatus_t (19 bytes total)
 *   LAND ack : 'A' 0x82 state
 *   RANGES   : 'A' 0x83 + 17 bytes, see ahoverRanges_t (19 bytes total)
 *   STATS    : 'A' 0x84 dir + 16 bytes, see ahoverRangeStat_t (19 bytes total)
 *   RESET ack: 'A' 0x85
 *
 * LAND has the same effect as ahover.land = 1: cancel the preflight
 * sequence, or start a controlled landing. The emergency stop is NOT part of
 * this protocol: it is the firmware supervisor's own CRTP command (header
 * 0x91, payload 0x03), which works even if this app has stopped running.
 *
 * Pure logic, host-testable. Multi-byte fields are little-endian.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define AHOVER_PROTO_MAGIC        0x41u   /* 'A' */
#define AHOVER_PROTO_CMD_STATUS   0x01u
#define AHOVER_PROTO_CMD_LAND     0x02u
#define AHOVER_PROTO_CMD_RANGES   0x03u
#define AHOVER_PROTO_CMD_STATS    0x04u
#define AHOVER_PROTO_CMD_STATS_RESET 0x05u
#define AHOVER_PROTO_REPLY        0x80u
#define AHOVER_PROTO_STATUS_LEN   19u     /* fits one 20-byte BLE packet with the header */
#define AHOVER_PROTO_RANGES_LEN   19u
#define AHOVER_PROTO_STATS_LEN    19u

/* Status flag bits */
#define AHOVER_STATUS_FLIGHT_BUILD   (1u << 0)
#define AHOVER_STATUS_ENABLED        (1u << 1)
#define AHOVER_STATUS_RECORDING      (1u << 2)
#define AHOVER_STATUS_USB_POWER      (1u << 3)
#define AHOVER_STATUS_EXTERNAL_SP    (1u << 4)
#define AHOVER_STATUS_WATCHDOG       (1u << 5)
#define AHOVER_STATUS_ARMED          (1u << 6)
#define AHOVER_STATUS_HORIZ_ADVISORY (1u << 7)   /* BENCH: side clearance not enforced */

typedef struct {
  uint8_t  state;       /* ahoverState_t                  */
  uint8_t  reason;      /* ahoverReason_t                 */
  uint8_t  pfPhase;
  uint8_t  trigger;     /* ahoverTrigPhase_t              */
  uint8_t  flags;       /* AHOVER_STATUS_*                */
  int16_t  zCm;         /* estimated height, cm           */
  uint16_t vbatMv;
  uint32_t pfFailed;    /* AHOVER_PF_* bits failing       */
  uint16_t recCount;    /* records in the onboard log     */
  uint16_t airDs;       /* time since takeoff, 0.1 s      */
} ahoverStatus_t;

/* RANGES reply. Masks use the range index bits (0 front, 1 back, 2 left,
 * 3 right, 4 up, 5 down). */
typedef struct {
  uint8_t  seq;          /* low byte of the snapshot counter (shows updates) */
  uint8_t  validMask;    /* rangeMm[i] is a valid measurement               */
  uint8_t  blockedRaw;   /* horizontal: latest sample closer than clearance */
  uint8_t  blockedHeld;  /* horizontal: as used by the preflight check      */
  uint8_t  clearCm;      /* clearance in use, cm                            */
  uint16_t rangeMm[6];   /* raw, 32767 = no target                          */
} ahoverRanges_t;

/* STATS reply: counters of one sensor since the last STATS_RESET. */
typedef struct {
  uint8_t  dir;
  uint16_t samples, valid, blocked, flips, spikes, minValidMm, maxValidMm, lastMm;
} ahoverRangeStatMsg_t;

/** Encode a STATUS reply into @p out (at least AHOVER_PROTO_STATUS_LEN bytes).
 *  Returns the number of bytes written. */
size_t ahoverProtoEncodeStatus(const ahoverStatus_t* st, uint8_t* out);

/** Decode a STATUS reply payload. Returns false if it is not one. */
bool ahoverProtoDecodeStatus(const uint8_t* in, size_t len, ahoverStatus_t* st);

size_t ahoverProtoEncodeRanges(const ahoverRanges_t* r, uint8_t* out);
bool   ahoverProtoDecodeRanges(const uint8_t* in, size_t len, ahoverRanges_t* r);
size_t ahoverProtoEncodeStat(const ahoverRangeStatMsg_t* m, uint8_t* out);
bool   ahoverProtoDecodeStat(const uint8_t* in, size_t len, ahoverRangeStatMsg_t* m);
