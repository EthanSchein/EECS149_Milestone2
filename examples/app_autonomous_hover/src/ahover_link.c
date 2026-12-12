/**
 * ahover_link.c - App channel command task.
 *
 * Firmware path of a command sent from a phone or Mac over Bluetooth LE:
 *   nRF51 (BLE GATT write to the CRTP characteristic)
 *     -> syslink SYSLINK_RADIO_RAW -> radiolink.c -> CRTP RX task
 *     -> platformservice.c (port 13, channel 2) -> app_channel.c queue
 *     -> appchannelReceiveDataPacket() here.
 * Replies take the reverse path and leave the STM32 when the next packet from
 * the client arrives (the nRF51/STM32 radio link is request/response), which
 * is why clients poll.
 *
 * CRTP only listens to one link: while a client has the USB link open
 * (cfclient/cflib connected over USB), Bluetooth packets are not processed.
 * Unplugging the cable switches back to the radio/BLE link (usb.c).
 *
 * The task never blocks the flight: it runs below the flight and sensor tasks
 * (priority 1 against 2), it only reads shared status (the app's and the
 * core's, and the latest log record), sets the same self-clearing request
 * flag as the ahover.land parameter, and posts START requests, which only the
 * flight task decides (ahover_start.h). Its replies are queued without
 * waiting: when the link's queue is full they are dropped.
 */
#include "ahover_link.h"

#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "app_channel.h"
#include "static_mem.h"
#include "system.h"

#define DEBUG_MODULE "AHOVER"
#include "debug.h"

#include "ahover_config.h"
#include "ahover_datalog.h"
#include "ahover_flight.h"
#include "ahover_main.h"
#include "ahover_proto.h"
#include "ahover_sensors.h"
#include "ahover_watchdog.h"

STATIC_MEM_TASK_ALLOC(ahoverLinkTask, AHOVER_LINK_TASK_STACK);
static void ahoverLinkTask(void* param);

static void buildStatus(ahoverStatus_t* st) {
  ahoverSnapshot_t snap;
  ahoverSensorsGetSnapshot(&snap);

  memset(st, 0, sizeof(*st));
  st->state   = ahoverFlightGetState();
  st->reason  = ahoverFlightGetReason();
  st->pfPhase = ahoverTlm.pfPhase;
  st->token   = ahoverFlightStartToken();

  uint8_t flags = ahoverTlm.flags;
  if (ahoverParams.flightBuild)       { flags |= AHOVER_STATUS_FLIGHT_BUILD; }
  if (ahoverTlm.startReady)           { flags |= AHOVER_STATUS_READY; }
  if (ahoverDatalogIsRecording())     { flags |= AHOVER_STATUS_RECORDING; }
  if (snap.usbPower)                  { flags |= AHOVER_STATUS_USB_POWER; }
  if (ahoverWatchdogTripped())        { flags |= AHOVER_STATUS_WATCHDOG; }
  st->flags = flags;

  if (isfinite(snap.z)) {
    float cm = snap.z * 100.0f;
    cm = (cm > 32767.0f) ? 32767.0f : ((cm < -32767.0f) ? -32767.0f : cm);
    st->zCm = (int16_t)cm;
  }
  if (isfinite(snap.vbat) && snap.vbat > 0.0f && snap.vbat < 65.0f) {
    st->vbatMv = (uint16_t)(snap.vbat * 1000.0f);
  }
  st->pfFailed = ahoverTlm.pfFailed;
  st->recCount = ahoverDatalogCount();
  const uint32_t ds = ahoverTlm.airMs / 100u;
  st->airDs = (uint16_t)((ds > 0xFFFFu) ? 0xFFFFu : ds);
}

static void buildRanges(ahoverRanges_t* r) {
  ahoverSnapshot_t snap;
  ahoverSensorsGetSnapshot(&snap);
  memset(r, 0, sizeof(*r));
  r->seq = (uint8_t)(snap.seq & 0xFFu);
  r->validMask = snap.rangeValid;
  r->blockedRaw = ahoverTlm.horizRaw;
  r->blockedHeld = ahoverTlm.horizHeld;
  r->clearCm = ahoverTlm.clearCm;
  for (int i = 0; i < AHOVER_RANGE_COUNT; i++) {
    r->rangeMm[i] = snap.rangeMm[i];
  }
}

static int16_t clampI16(float v) {
  if (!isfinite(v)) {
    return INT16_MIN;
  }
  return (int16_t)((v > 32767.0f) ? 32767.0f : ((v < -32767.0f) ? -32767.0f : v));
}

static int8_t clampI8(float v) {
  if (!isfinite(v)) {
    return INT8_MIN;
  }
  return (int8_t)((v > 127.0f) ? 127.0f : ((v < -127.0f) ? -127.0f : v));
}

static uint8_t satU8(uint16_t v) {
  return (v > 0xFFu) ? 0xFFu : (uint8_t)v;
}

/* The core's view of the latest step, as published by the flight task. The
 * fields are read without a lock: a reply may mix two consecutive steps,
 * which is fine for a display. */
static void buildInsp(ahoverInspMsg_t* m) {
  memset(m, 0, sizeof(*m));
  m->mode         = ahoverInsp.mode;
  m->flags        = ahoverInsp.flags;
  m->wallMm       = clampI16(ahoverInsp.wallM * 1000.0f);
  m->floorMm      = clampI16(ahoverInsp.floorM * 1000.0f);
  m->wallCmdCmps  = clampI8(ahoverInsp.wallCmd * 100.0f);
  m->floorCmdCmps = clampI8(ahoverInsp.floorCmd * 100.0f);
  m->monWall      = ahoverInsp.monW;
  m->monFloor     = ahoverInsp.monF;
  m->verdict      = ahoverInsp.verdict;
  m->retreats     = ahoverInsp.retreats;
  m->hovers       = ahoverInsp.hovers;
  m->incWall      = satU8(ahoverInsp.incW);
  m->incFloor     = satU8(ahoverInsp.incF);
  m->xCm          = clampI16(ahoverInsp.x * 100.0f);
}

/* LIVE: the snapshot the pieces are served from, and its number. Only this
 * task touches them. */
static ahoverRecord_t liveRecord;
static uint8_t liveSeq;

static void buildStat(uint8_t dir, ahoverRangeStatMsg_t* m) {
  ahoverRangeStat_t st;
  ahoverSensorsGetRangeStat(dir, &st);
  memset(m, 0, sizeof(*m));
  m->dir = dir;
  m->samples = st.samples;
  m->valid = st.valid;
  m->blocked = st.blocked;
  m->flips = st.flips;
  m->spikes = st.spikes;
  m->minValidMm = st.minValidMm;
  m->maxValidMm = st.maxValidMm;
  m->lastMm = st.lastMm;
}

/* START: post the request, then wait for the flight task's decision (at most
 * one of its cycles normally). If the flight task does not answer, reply
 * PENDING: the request then expires there and is never acted on late. */
static void handleStart(uint8_t token, uint8_t nonce, ahoverStartReply_t* r) {
  const uint32_t seq = ahoverFlightPostStart(token, nonce);
  for (uint32_t waited = 0; waited < AHOVER_START_REPLY_WAIT_MS; waited += 10) {
    if (ahoverFlightStartDecision(seq, r)) {
      return;
    }
    vTaskDelay(M2T(10));
  }
  if (ahoverFlightStartDecision(seq, r)) {
    return;
  }
  memset(r, 0, sizeof(*r));
  r->nonce = nonce;
  r->result = AHOVER_START_PENDING;
  r->state = ahoverFlightGetState();
  r->token = ahoverFlightStartToken();
}

/* One request from a client, one reply (or none). */
static void handlePacket(const uint8_t* rx, size_t n, uint8_t* tx) {
  if (n < 2 || rx[0] != AHOVER_PROTO_MAGIC) {
    return;
  }

  switch (rx[1]) {
    case AHOVER_PROTO_CMD_STATUS: {
      ahoverStatus_t st;
      buildStatus(&st);
      const size_t len = ahoverProtoEncodeStatus(&st, tx);
      appchannelSendDataPacket(tx, len);   /* non-blocking */
      break;
    }

    case AHOVER_PROTO_CMD_LAND:
      /* Consumed by the flight task: cancels PREFLIGHT, makes the core land
       * in FLIGHT, ignored otherwise. */
      ahoverParams.land = 1;
      DEBUG_PRINT("land requested over the app channel\n");
      tx[0] = AHOVER_PROTO_MAGIC;
      tx[1] = AHOVER_PROTO_REPLY | AHOVER_PROTO_CMD_LAND;
      tx[2] = ahoverFlightGetState();
      appchannelSendDataPacket(tx, 3);
      break;

    case AHOVER_PROTO_CMD_RANGES: {
      ahoverRanges_t r;
      buildRanges(&r);
      appchannelSendDataPacket(tx, ahoverProtoEncodeRanges(&r, tx));
      break;
    }

    case AHOVER_PROTO_CMD_STATS: {
      if (n < 3 || rx[2] >= AHOVER_RANGE_COUNT) {
        break;
      }
      ahoverRangeStatMsg_t m;
      buildStat(rx[2], &m);
      appchannelSendDataPacket(tx, ahoverProtoEncodeStat(&m, tx));
      break;
    }

    case AHOVER_PROTO_CMD_INSP: {
      ahoverInspMsg_t m;
      buildInsp(&m);
      appchannelSendDataPacket(tx, ahoverProtoEncodeInsp(&m, tx));
      break;
    }

    case AHOVER_PROTO_CMD_LIVE: {
      if (n < 4) {
        break;
      }
      if (rx[2] == 0) {
        /* First piece: take a new snapshot of the latest record. */
        ahoverDatalogGetLatest(&liveRecord);
        liveSeq++;
      }
      const size_t len = ahoverProtoEncodeLive(liveSeq, rx[2], (const uint8_t*)&liveRecord, sizeof(liveRecord),
                                               rx[3], tx);
      appchannelSendDataPacket(tx, len);
      break;
    }

    case AHOVER_PROTO_CMD_STATS_RESET:
      ahoverSensorsResetRangeStats();
      tx[0] = AHOVER_PROTO_MAGIC;
      tx[1] = AHOVER_PROTO_REPLY | AHOVER_PROTO_CMD_STATS_RESET;
      appchannelSendDataPacket(tx, 2);
      break;

    case AHOVER_PROTO_CMD_START: {
      if (n < 4) {
        break;
      }
      ahoverStartReply_t r;
      handleStart(rx[2], rx[3], &r);
      appchannelSendDataPacket(tx, ahoverProtoEncodeStartReply(&r, tx));
      break;
    }

    default:
      break;
  }
}

static void ahoverLinkTask(void* param) {
  (void)param;
  systemWaitStart();

  uint8_t rx[APPCHANNEL_MTU];
  uint8_t tx[APPCHANNEL_MTU];

  while (1) {
    const size_t n = appchannelReceiveDataPacket(rx, sizeof(rx), 1000);
    handlePacket(rx, n, tx);
  }
}

void ahoverLinkInit(void) {
  STATIC_MEM_TASK_CREATE(ahoverLinkTask, ahoverLinkTask, "AHV-LINK", NULL, AHOVER_LINK_TASK_PRI);
}
