/**
 * ahover_proto.c - App channel protocol encoding. See ahover_proto.h.
 */
#include "ahover_proto.h"

#include <string.h>

static void put16(uint8_t* p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t* p, uint32_t v) {
  for (int i = 0; i < 4; i++) {
    p[i] = (uint8_t)((v >> (8 * i)) & 0xFFu);
  }
}

static uint16_t get16(const uint8_t* p) {
  return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t get32(const uint8_t* p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

size_t ahoverProtoEncodeStatus(const ahoverStatus_t* st, uint8_t* out) {
  out[0] = AHOVER_PROTO_MAGIC;
  out[1] = AHOVER_PROTO_REPLY | AHOVER_PROTO_CMD_STATUS;
  out[2] = st->state;
  out[3] = st->reason;
  out[4] = st->pfPhase;
  out[5] = st->trigger;
  out[6] = st->flags;
  put16(&out[7], (uint16_t)st->zCm);
  put16(&out[9], st->vbatMv);
  put32(&out[11], st->pfFailed);
  put16(&out[15], st->recCount);
  put16(&out[17], st->airDs);
  return AHOVER_PROTO_STATUS_LEN;
}

bool ahoverProtoDecodeStatus(const uint8_t* in, size_t len, ahoverStatus_t* st) {
  if (len < AHOVER_PROTO_STATUS_LEN || in[0] != AHOVER_PROTO_MAGIC ||
      in[1] != (AHOVER_PROTO_REPLY | AHOVER_PROTO_CMD_STATUS)) {
    return false;
  }
  memset(st, 0, sizeof(*st));
  st->state    = in[2];
  st->reason   = in[3];
  st->pfPhase  = in[4];
  st->trigger  = in[5];
  st->flags    = in[6];
  st->zCm      = (int16_t)get16(&in[7]);
  st->vbatMv   = get16(&in[9]);
  st->pfFailed = get32(&in[11]);
  st->recCount = get16(&in[15]);
  st->airDs    = get16(&in[17]);
  return true;
}

size_t ahoverProtoEncodeRanges(const ahoverRanges_t* r, uint8_t* out) {
  out[0] = AHOVER_PROTO_MAGIC;
  out[1] = AHOVER_PROTO_REPLY | AHOVER_PROTO_CMD_RANGES;
  out[2] = r->seq;
  out[3] = r->validMask;
  out[4] = r->blockedRaw;
  out[5] = r->blockedHeld;
  out[6] = r->clearCm;
  for (int i = 0; i < 6; i++) {
    put16(&out[7 + 2 * i], r->rangeMm[i]);
  }
  return AHOVER_PROTO_RANGES_LEN;
}

bool ahoverProtoDecodeRanges(const uint8_t* in, size_t len, ahoverRanges_t* r) {
  if (len < AHOVER_PROTO_RANGES_LEN || in[0] != AHOVER_PROTO_MAGIC ||
      in[1] != (AHOVER_PROTO_REPLY | AHOVER_PROTO_CMD_RANGES)) {
    return false;
  }
  memset(r, 0, sizeof(*r));
  r->seq = in[2];
  r->validMask = in[3];
  r->blockedRaw = in[4];
  r->blockedHeld = in[5];
  r->clearCm = in[6];
  for (int i = 0; i < 6; i++) {
    r->rangeMm[i] = get16(&in[7 + 2 * i]);
  }
  return true;
}

size_t ahoverProtoEncodeStat(const ahoverRangeStatMsg_t* m, uint8_t* out) {
  out[0] = AHOVER_PROTO_MAGIC;
  out[1] = AHOVER_PROTO_REPLY | AHOVER_PROTO_CMD_STATS;
  out[2] = m->dir;
  const uint16_t v[8] = { m->samples, m->valid, m->blocked, m->flips, m->spikes,
                          m->minValidMm, m->maxValidMm, m->lastMm };
  for (int i = 0; i < 8; i++) {
    put16(&out[3 + 2 * i], v[i]);
  }
  return AHOVER_PROTO_STATS_LEN;
}

bool ahoverProtoDecodeStat(const uint8_t* in, size_t len, ahoverRangeStatMsg_t* m) {
  if (len < AHOVER_PROTO_STATS_LEN || in[0] != AHOVER_PROTO_MAGIC ||
      in[1] != (AHOVER_PROTO_REPLY | AHOVER_PROTO_CMD_STATS)) {
    return false;
  }
  memset(m, 0, sizeof(*m));
  m->dir = in[2];
  uint16_t* const v[8] = { &m->samples, &m->valid, &m->blocked, &m->flips, &m->spikes,
                           &m->minValidMm, &m->maxValidMm, &m->lastMm };
  for (int i = 0; i < 8; i++) {
    *v[i] = get16(&in[3 + 2 * i]);
  }
  return true;
}
