/**
 * ahover_start.c - Whether a START request may begin a mission. See
 * ahover_start.h.
 */
#include "ahover_start.h"

#include <string.h>

#include "ahover_config.h"
#include "ahover_types.h"

static uint8_t nextToken(uint8_t t) {
  return (t >= 255u) ? 1u : (uint8_t)(t + 1u);
}

void ahoverStarterInit(ahoverStarter_t* s, uint8_t seed) {
  memset(s, 0, sizeof(*s));
  s->token = (seed == 0u) ? 1u : seed;
}

void ahoverStarterNewToken(ahoverStarter_t* s) {
  s->token = nextToken(s->token);
}

bool ahoverStarterDecide(ahoverStarter_t* s, const ahoverStartRequest_t* req, uint8_t state, uint32_t failed,
                         uint32_t nowMs, ahoverStartReply_t* reply) {
  /* A repeat of a request already decided: the same answer, nothing else. */
  for (int i = 0; i < AHOVER_START_HISTORY; i++) {
    if (s->history[i].used && s->history[i].token == req->token && s->history[i].nonce == req->nonce) {
      *reply = s->history[i].reply;
      return false;
    }
  }

  ahoverStartReply_t r;
  memset(&r, 0, sizeof(r));
  r.nonce = req->nonce;
  r.state = state;

  const int32_t age = (int32_t)(nowMs - req->postedMs);
  if (age > (int32_t)AHOVER_START_MAX_AGE_MS) {
    r.result = AHOVER_START_EXPIRED;
  } else if (state != AHOVER_STATE_IDLE) {
    r.result = AHOVER_START_STATE;
  } else if (req->token != s->token) {
    r.result = AHOVER_START_TOKEN;
  } else if (failed != 0u) {
    r.result = AHOVER_START_CHECKS;
    r.failed = failed;
  } else {
    r.result = AHOVER_START_ACCEPTED;
    s->token = nextToken(s->token);   /* this token has been used */
  }
  r.token = s->token;

  s->history[s->next].used = true;
  s->history[s->next].token = req->token;
  s->history[s->next].nonce = req->nonce;
  s->history[s->next].reply = r;
  s->next = (uint8_t)((s->next + 1u) % AHOVER_START_HISTORY);
  *reply = r;
  return r.result == AHOVER_START_ACCEPTED;
}

const char* ahoverStartResultName(uint8_t result) {
  static const char* const names[] = {
#define AHOVER_X(name, str) str,
    AHOVER_START_RESULT_LIST(AHOVER_X)
#undef AHOVER_X
  };
  return (result < AHOVER_START_RESULT_COUNT) ? names[result] : "?";
}
