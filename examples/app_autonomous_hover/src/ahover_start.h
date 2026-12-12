/**
 * ahover_start.h - The Bluetooth start command: whether a START request may
 * begin a mission.
 *
 * A mission starts when a client (tools/ahover_ble.py monitor, key s) sends
 * START over the app channel and the flight task accepts it. The flight task
 * decides, at its next cycle, with the preflight checks of that cycle. It
 * accepts only if all of these hold:
 *
 *   state   the app is in IDLE: not still initialising, not already starting,
 *           flying or landing, not in DONE (the finished mission's log is still
 *           being frozen) and not in FAULT;
 *   token   the request carries the current start token. The drone publishes
 *           it in every STATUS reply and changes it each time it (re)enters
 *           IDLE and each time it accepts a start. A START is therefore only
 *           valid from a client that has received a status of this very IDLE
 *           period, i.e. has a working two-way link and has seen that the
 *           drone is waiting: not from before a reboot, not from before the
 *           last mission ended, never a repeat of an accepted start;
 *   checks  every enforced preflight gate check passes: the same checks, with
 *           the same mask, as for the hand gesture this replaces (USB
 *           unplugged on flight images, battery, level, on the ground, side
 *           clearance, supervisor ready, no external setpoints, parameters
 *           consistent, ...);
 *   fresh   the flight task got to the request within AHOVER_START_MAX_AGE_MS:
 *           a request it could not decide in time is refused, never acted on
 *           late.
 *
 * An accepted START only begins the preflight sequence (5 s countdown, Kalman
 * reset, convergence, final checks, arming), which every existing check and
 * cancel still guards.
 *
 * The link is lossy, and the client repeats a request until it gets an
 * answer. Each key press carries a nonce chosen by the client; a repeat (same
 * token and nonce) gets the answer of the first and has no effect of its own.
 * One key press can never start two missions, and an accepted start is never
 * reported as refused.
 *
 * Pure logic, host-testable.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Codes are sent to the client: append new ones. The tools read the names. */
#define AHOVER_START_RESULT_LIST(X)                                                          \
  X(PENDING,  "no decision: the flight task did not get to it")                              \
  X(ACCEPTED, "accepted: preflight countdown started")                                       \
  X(STATE,    "refused: the drone is not waiting for a start")                               \
  X(TOKEN,    "refused: the drone's status changed since it was read")                       \
  X(CHECKS,   "refused: a preflight check fails")                                            \
  X(EXPIRED,  "refused: the request was too old when the flight task got to it")

typedef enum {
#define AHOVER_X(name, str) AHOVER_START_##name,
  AHOVER_START_RESULT_LIST(AHOVER_X)
#undef AHOVER_X
  AHOVER_START_RESULT_COUNT
} ahoverStartResult_t;

typedef struct {
  uint8_t  token;      /* the start token the client last read in STATUS */
  uint8_t  nonce;      /* chosen by the client, one per key press        */
  uint32_t postedMs;   /* when the request reached the drone             */
} ahoverStartRequest_t;

typedef struct {
  uint8_t  nonce;      /* echoes the request                             */
  uint8_t  result;     /* ahoverStartResult_t                            */
  uint8_t  state;      /* ahoverState_t when it was decided              */
  uint8_t  token;      /* the start token after the decision             */
  uint32_t failed;     /* AHOVER_PF_* bits failing (result CHECKS)       */
} ahoverStartReply_t;

/* Repeats recognised: the last few decisions. */
#define AHOVER_START_HISTORY 4

typedef struct {
  uint8_t token;       /* current start token, never 0                   */
  struct {
    bool used;
    uint8_t token, nonce;
    ahoverStartReply_t reply;
  } history[AHOVER_START_HISTORY];
  uint8_t next;        /* history slot to overwrite next                 */
} ahoverStarter_t;

/** @p seed: any value (0 is mapped to 1), so that tokens differ between boots. */
void ahoverStarterInit(ahoverStarter_t* s, uint8_t seed);

/** The app (re)entered IDLE: a new period, a new token. */
void ahoverStarterNewToken(ahoverStarter_t* s);

/** Decide @p req: the answer for the client goes to @p reply. @p state:
 *  ahoverState_t now; @p failed: the enforced preflight gate checks failing
 *  now (only meaningful in IDLE). Returns true only if THIS call accepted a
 *  start: the token has changed and the caller must begin the preflight
 *  sequence. A repeat of an accepted request gets the reply ACCEPTED again
 *  but returns false: it starts nothing. */
bool ahoverStarterDecide(ahoverStarter_t* s, const ahoverStartRequest_t* req, uint8_t state, uint32_t failed,
                         uint32_t nowMs, ahoverStartReply_t* reply);

const char* ahoverStartResultName(uint8_t result);
