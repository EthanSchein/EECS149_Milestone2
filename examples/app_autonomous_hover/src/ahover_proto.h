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
 *                                           0x04 STATS <dir 0..5>, 0x05 STATS_RESET,
 *                                           0x06 INSP, 0x07 LIVE <offset> <len>,
 *                                           0x08 START <token> <nonce>
 *   STATUS   : 'A' 0x81 + 17 bytes, see ahoverStatus_t (19 bytes total)
 *   LAND ack : 'A' 0x82 state
 *   RANGES   : 'A' 0x83 + 17 bytes, see ahoverRanges_t (19 bytes total)
 *   STATS    : 'A' 0x84 dir + 16 bytes, see ahoverRangeStat_t (19 bytes total)
 *   RESET ack: 'A' 0x85
 *   INSP     : 'A' 0x86 + 17 bytes, see ahoverInspMsg_t (19 bytes total)
 *   LIVE     : 'A' 0x87 seq offset + up to 26 bytes of the latest log record
 *   START    : 'A' 0x88 nonce result state token failed(4), see
 *              ahoverStartReply_t (10 bytes total)
 *
 * LIVE returns the newest ahoverRecord_t (ahover_ringlog.h: all sensors, the
 * state estimate and the core's view of the step) in pieces, since one record
 * (72 bytes) is larger than a packet. A request with offset 0 takes a snapshot
 * of the latest record and increments seq; requests with other offsets read
 * from that snapshot. Every reply carries seq and offset, so a client can put
 * the pieces of one snapshot together and discard any that arrive late.
 *
 * Reply sizes and the two Bluetooth characteristics: the nRF51 notifies each
 * packet on "crtp" cut to 20 bytes (header + 19), and complete on "crtpdown"
 * in two segments. All replies except LIVE fit the first; a LIVE client states
 * how many bytes it can take (15 on "crtp", 26 on "crtpdown").
 *
 * LAND has the same effect as ahover.land = 1: cancel the preflight
 * sequence, or make the core land. The emergency stop is NOT part of
 * this protocol: it is the firmware supervisor's own CRTP command (header
 * 0x91, payload 0x03), which works even if this app has stopped running.
 *
 * START asks for a mission (ahover_start.h). <token> is the start token of
 * the latest STATUS reply, <nonce> one value per key press (a repeated
 * request gets the first one's answer). The reply says whether the flight
 * task accepted it and, if a preflight check failed, which ones.
 *
 * Pure logic, host-testable. Multi-byte fields are little-endian.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ahover_start.h"

#define AHOVER_PROTO_MAGIC        0x41u   /* 'A' */
#define AHOVER_PROTO_CMD_STATUS   0x01u
#define AHOVER_PROTO_CMD_LAND     0x02u
#define AHOVER_PROTO_CMD_RANGES   0x03u
#define AHOVER_PROTO_CMD_STATS    0x04u
#define AHOVER_PROTO_CMD_STATS_RESET 0x05u
#define AHOVER_PROTO_CMD_INSP     0x06u
#define AHOVER_PROTO_CMD_LIVE     0x07u
#define AHOVER_PROTO_CMD_START    0x08u
#define AHOVER_PROTO_REPLY        0x80u
#define AHOVER_PROTO_STATUS_LEN   19u     /* fits one 20-byte BLE packet with the header */
#define AHOVER_PROTO_RANGES_LEN   19u
#define AHOVER_PROTO_STATS_LEN    19u
#define AHOVER_PROTO_INSP_LEN     19u
#define AHOVER_PROTO_START_LEN    10u
#define AHOVER_PROTO_LIVE_HEADER  4u      /* 'A', 0x87, seq, offset */
#define AHOVER_PROTO_LIVE_MAX_DATA 26u    /* fills a 30-byte app-channel packet */

/* Status flag bits */
#define AHOVER_STATUS_FLIGHT_BUILD   (1u << 0)
#define AHOVER_STATUS_READY          (1u << 1)   /* IDLE, every start check passes: s would start */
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
  uint8_t  token;       /* start token, to echo in START  */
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

/* INSP reply: the core's view of the latest step (contracts and mode). On the
 * ground it carries the perception preview (flag AHOVER_INSP_PREVIEW). */
typedef struct {
  uint8_t  mode;         /* insp_mode_t, 0xFF = core not flying             */
  uint8_t  flags;        /* AHOVER_INSP_* (ahover_hal.h)                    */
  int16_t  wallMm;       /* margins, mm                                     */
  int16_t  floorMm;
  int8_t   wallCmdCmps;  /* governor commands, cm/s (+ = closing)           */
  int8_t   floorCmdCmps;
  uint8_t  monWall;      /* AHOVER_MONBIT_* (1 = violated)                  */
  uint8_t  monFloor;
  uint8_t  verdict;      /* ahoverVerdict_t of the last finished flight     */
  uint8_t  retreats;     /* times RETREAT / HOVER were entered              */
  uint8_t  hovers;
  uint8_t  incWall;      /* inconclusive (invalid-margin) steps, saturating */
  uint8_t  incFloor;
  int16_t  xCm;          /* distance flown along the wall, cm               */
} ahoverInspMsg_t;

/** Encode a STATUS reply into @p out (at least AHOVER_PROTO_STATUS_LEN bytes).
 *  Returns the number of bytes written. */
size_t ahoverProtoEncodeStatus(const ahoverStatus_t* st, uint8_t* out);

/** Decode a STATUS reply payload. Returns false if it is not one. */
bool ahoverProtoDecodeStatus(const uint8_t* in, size_t len, ahoverStatus_t* st);

size_t ahoverProtoEncodeRanges(const ahoverRanges_t* r, uint8_t* out);
bool   ahoverProtoDecodeRanges(const uint8_t* in, size_t len, ahoverRanges_t* r);
size_t ahoverProtoEncodeStat(const ahoverRangeStatMsg_t* m, uint8_t* out);
bool   ahoverProtoDecodeStat(const uint8_t* in, size_t len, ahoverRangeStatMsg_t* m);
size_t ahoverProtoEncodeInsp(const ahoverInspMsg_t* m, uint8_t* out);
bool   ahoverProtoDecodeInsp(const uint8_t* in, size_t len, ahoverInspMsg_t* m);

/** START reply (AHOVER_PROTO_START_LEN bytes). */
size_t ahoverProtoEncodeStartReply(const ahoverStartReply_t* r, uint8_t* out);
bool   ahoverProtoDecodeStartReply(const uint8_t* in, size_t len, ahoverStartReply_t* r);

/** Encode one piece of a LIVE reply: bytes [@p offset, @p offset + n) of
 *  @p record, where n = min(@p wantLen, AHOVER_PROTO_LIVE_MAX_DATA, what is
 *  left of the record). An offset at or beyond the end gives a reply without
 *  data. @p out needs AHOVER_PROTO_LIVE_HEADER + AHOVER_PROTO_LIVE_MAX_DATA
 *  bytes. Returns the number of bytes written. */
size_t ahoverProtoEncodeLive(uint8_t seq, uint8_t offset, const uint8_t* record, size_t recordLen,
                             uint8_t wantLen, uint8_t* out);

/** Decode a LIVE reply. @p data points into @p in. Returns false if it is not one. */
bool   ahoverProtoDecodeLive(const uint8_t* in, size_t len, uint8_t* seq, uint8_t* offset,
                             const uint8_t** data, size_t* dataLen);
