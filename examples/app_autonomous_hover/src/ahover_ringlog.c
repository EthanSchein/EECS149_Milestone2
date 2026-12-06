/**
 * ahover_ringlog.c - Record ring and memory image. See ahover_ringlog.h.
 */
#include "ahover_ringlog.h"

#include <string.h>

#define RECORD_SIZE ((uint32_t)sizeof(ahoverRecord_t))
#define HEADER_SIZE ((uint32_t)sizeof(ahoverLogHeader_t))
#define PARAMS_SIZE ((uint32_t)sizeof(ahoverLogParams_t))
#define PREFIX_SIZE (HEADER_SIZE + PARAMS_SIZE)   /* offset of the first record */

static ahoverRecord_t* slot(const ahoverRing_t* r, uint16_t i) {
  return (i < r->n0) ? &r->seg0[i] : &r->seg1[i - r->n0];
}

void ahoverRingInit(ahoverRing_t* r, ahoverRecord_t* seg0, uint16_t n0,
                    ahoverRecord_t* seg1, uint16_t n1) {
  r->seg0 = seg0;
  r->n0 = seg0 ? n0 : 0;
  r->seg1 = seg1;
  r->n1 = seg1 ? n1 : 0;
  r->capacity = (uint16_t)(r->n0 + r->n1);
  ahoverRingClear(r);
}

void ahoverRingClear(ahoverRing_t* r) {
  r->head = 0;
  r->count = 0;
  r->total = 0;
  if (r->n0) {
    memset(r->seg0, 0, (size_t)r->n0 * RECORD_SIZE);
  }
  if (r->n1) {
    memset(r->seg1, 0, (size_t)r->n1 * RECORD_SIZE);
  }
}

void ahoverRingPush(ahoverRing_t* r, const ahoverRecord_t* rec) {
  if (r->capacity == 0) {
    return;
  }
  memcpy(slot(r, r->head), rec, RECORD_SIZE);
  r->head = (uint16_t)((r->head + 1u) % r->capacity);
  if (r->count < r->capacity) {
    r->count++;
  }
  r->total++;
}

uint16_t ahoverRingOldestIndex(const ahoverRing_t* r) {
  if (r->count < r->capacity) {
    return 0;
  }
  return r->head;   /* full: the next slot to overwrite is the oldest */
}

uint32_t ahoverRingImageSize(const ahoverRing_t* r) {
  return PREFIX_SIZE + (uint32_t)r->capacity * RECORD_SIZE;
}

bool ahoverRingTouchesRecords(const ahoverRing_t* r, uint32_t addr, uint32_t len) {
  const uint32_t size = ahoverRingImageSize(r);
  if (len == 0 || addr >= size) {
    return false;
  }
  /* The records run from the end of the prefix to the end of the image. */
  return (len > PREFIX_SIZE) || (addr > PREFIX_SIZE - len);
}

void ahoverRingMakeHeader(const ahoverRing_t* r, const ahoverLogMeta_t* meta, ahoverLogHeader_t* h) {
  memset(h, 0, sizeof(*h));
  h->magic          = AHOVER_LOG_MAGIC;
  h->version        = AHOVER_LOG_VERSION;
  h->headerSize     = (uint8_t)PREFIX_SIZE;
  h->recordSize     = (uint8_t)RECORD_SIZE;
  h->flightBuild    = meta->flightBuild;
  h->capacity       = r->capacity;
  h->count          = r->count;
  h->oldestIndex    = ahoverRingOldestIndex(r);
  h->sampleHz       = meta->sampleHz;
  h->totalWritten   = r->total;
  h->sessionStartMs = meta->sessionStartMs;
  h->recording      = meta->recording;
  h->finalState     = meta->finalState;
  h->finalReason    = meta->finalReason;
}

bool ahoverRingReadImage(const ahoverRing_t* r, const ahoverLogMeta_t* meta,
                         uint32_t addr, uint32_t len, uint8_t* out) {
  const uint32_t size = ahoverRingImageSize(r);
  if (addr > size || len > size - addr) {
    return false;
  }

  /* Part of the request inside the header (built on the fly). */
  if (addr < HEADER_SIZE && len > 0) {
    ahoverLogHeader_t h;
    ahoverRingMakeHeader(r, meta, &h);
    const uint32_t n = (len < HEADER_SIZE - addr) ? len : HEADER_SIZE - addr;
    memcpy(out, ((const uint8_t*)&h) + addr, n);
    out += n;
    addr += n;
    len -= n;
  }

  /* Part inside the parameter block (copied straight from the caller's meta:
   * this runs on the memory subsystem's small stack). */
  if (addr < PREFIX_SIZE && len > 0) {
    const uint32_t offset = addr - HEADER_SIZE;
    const uint32_t n = (len < PARAMS_SIZE - offset) ? len : PARAMS_SIZE - offset;
    memcpy(out, ((const uint8_t*)&meta->params) + offset, n);
    out += n;
    addr += n;
    len -= n;
  }

  /* Remainder: walk the slots, which may span both segments. */
  while (len > 0) {
    const uint32_t offset = addr - PREFIX_SIZE;
    const uint16_t i = (uint16_t)(offset / RECORD_SIZE);
    const uint32_t within = offset % RECORD_SIZE;
    const uint32_t n = (len < RECORD_SIZE - within) ? len : RECORD_SIZE - within;
    memcpy(out, ((const uint8_t*)slot(r, i)) + within, n);
    out += n;
    addr += n;
    len -= n;
  }
  return true;
}
