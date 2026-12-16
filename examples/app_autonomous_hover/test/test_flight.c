/**
 * test_flight.c - The flight task's state machine and the command link, the
 * real code, on the host.
 *
 * src/ahover_flight.c and src/ahover_link.c are compiled into this test as
 * they are. The firmware functions they call are host stubs (test/stubs/),
 * and behind those is a model:
 *   the drone        the kinematic model of test_hal.c (velocity follows the
 *                    setpoint with a lag); its sensors published at the
 *                    drivers' rates and ages; a Kalman estimate that the
 *                    kalman.resetEstimation parameter re-zeroes;
 *   the supervisor   arming, "flying" from the first setpoint until 2 s after
 *                    motors off, tumble, and its emergency stop (locked);
 *   the tasks        every 100 ms one sensor sample: the watchdog (sensor
 *                    task), then one flight-task cycle. A Bluetooth packet is
 *                    handled by the link task's own code; while it waits for
 *                    the flight task's decision, time and samples go on.
 * The onboard log (ahover_datalog.c), the watchdog (ahover_watchdog.c) and all
 * pure modules and the core are the real ones. Built as a FLIGHT image, so USB
 * power blocks a start.
 *
 * It checks: a mission started over Bluetooth; refusals when a preflight
 * condition fails, when the token is stale, in every other state, and when the
 * flight task could not answer in time; the state transitions after a mission
 * and the reset of everything that belongs to it; several missions in a row
 * with nothing restarted or reconnected; and the emergency stop, the contract
 * responses, the operator's land and the watchdog, before and after other
 * missions. Scenarios that latch until a power-cycle (emergency stop) run in a
 * child process forked from a freshly booted state.
 *
 * Build and run on the Mac:  make -C test   (AHOVER_TEST_VERBOSE=1: console)
 */
#include "../src/ahover_flight.c"
#include "../src/ahover_link.c"

#include <stdarg.h>
#include <stdio.h>

#include "mem.h"
#include <stdlib.h>
#include <sys/wait.h>
#include <unistd.h>

static int failures = 0;
static int checks = 0;

#define CHECK(cond)                                                          \
  do {                                                                       \
    checks++;                                                                \
    if (!(cond)) {                                                           \
      failures++;                                                            \
      printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);               \
    }                                                                        \
  } while (0)

#define CHECK_EQ(a, b)                                                       \
  do {                                                                       \
    checks++;                                                                \
    long _a = (long)(a), _b = (long)(b);                                     \
    if (_a != _b) {                                                          \
      failures++;                                                            \
      printf("  FAIL %s:%d: %s == %s (%ld != %ld)\n", __FILE__, __LINE__,    \
             #a, #b, _a, _b);                                                \
    }                                                                        \
  } while (0)

#define DEG (3.14159265f / 180.0f)

/* ------------------------------------------------------------------------ */
/* What ahover_main.c defines                                                */
/* ------------------------------------------------------------------------ */

ahoverParams_t ahoverParams = {
  .land        = 0,
  .vbatTakeoff = AHOVER_VBAT_TAKEOFF_MIN_V,
  .clearHoriz  = AHOVER_CLEAR_HORIZ_M,
  .geofence    = AHOVER_GEOFENCE_M,
  .varZMax     = AHOVER_VARZ_MAX,
  .flightBuild = AHOVER_FLIGHT_BUILD,
  .testStall   = 0,
  .horizDiag   = AHOVER_FLIGHT_BUILD ? 0 : 1,
};
ahoverTelemetry_t ahoverTlm;
ahoverInspParams_t ahoverInspParams;
ahoverInspTlm_t ahoverInsp = { .mode = AHOVER_INSP_MODE_NONE };

/* ------------------------------------------------------------------------ */
/* Time, console                                                             */
/* ------------------------------------------------------------------------ */

static uint32_t simMs = 100000;
static uint32_t usecCount;
static uint32_t delayAccumMs;
static void runSample(void);

TickType_t xTaskGetTickCount(void) { return simMs; }
uint64_t usecTimestamp(void) { return (uint64_t)simMs * 1000u + (usecCount++ % 1000u); }
uint32_t ulTaskNotifyTake(BaseType_t clearOnExit, TickType_t ticksToWait) {
  (void)clearOnExit;
  (void)ticksToWait;
  return 1;
}
void xTaskNotifyGive(TaskHandle_t task) { (void)task; }

/* The link task waits: meanwhile the clock runs and the sensor and flight
 * tasks do their cycles. */
void vTaskDelay(TickType_t ticks) {
  delayAccumMs += ticks;
  while (delayAccumMs >= AHOVER_SAMPLE_PERIOD_MS) {
    delayAccumMs -= AHOVER_SAMPLE_PERIOD_MS;
    runSample();
  }
}

#define CONSOLE_LINES 600
static char consoleText[CONSOLE_LINES][200];
static int consoleCount;
static bool verbose;

void stubDebugPrint(const char* fmt, ...) {
  char* line = consoleText[consoleCount % CONSOLE_LINES];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line, sizeof(consoleText[0]), fmt, ap);
  va_end(ap);
  consoleCount++;
  if (verbose) {
    printf("    [%7.1f] %s", (double)simMs * 0.001, line);
  }
}

static void consoleClear(void) { consoleCount = 0; }

/* Some console line since the last clear contains @p text. */
static bool consoleSaid(const char* text) {
  const int n = consoleCount < CONSOLE_LINES ? consoleCount : CONSOLE_LINES;
  for (int i = 0; i < n; i++) {
    if (strstr(consoleText[i], text)) {
      return true;
    }
  }
  return false;
}

/* ------------------------------------------------------------------------ */
/* Firmware status                                                           */
/* ------------------------------------------------------------------------ */

bool sensorsAreCalibrated(void) { return true; }
StateEstimatorType stateEstimatorGetType(void) { return StateEstimatorTypeKalman; }
ControllerType controllerGetType(void) { return ControllerTypePID; }

static int commanderPriority = COMMANDER_PRIORITY_DISABLE;
uint32_t commanderGetInactivityTime(void) { return 0; }      /* a client that keeps streaming */
int commanderGetActivePriority(void) { return commanderPriority; }
void commanderRelaxPriority(void) { commanderPriority = COMMANDER_PRIORITY_DISABLE; }

/* ------------------------------------------------------------------------ */
/* The drone                                                                 */
/* ------------------------------------------------------------------------ */

typedef struct {
  float x, y, z, vx, vy, vz, yawDeg, rollDeg;
  float wallY;                  /* the wall is the plane y = wallY (left) */
  float originX, originY;       /* where the Kalman estimate was last re-zeroed */
  uint16_t leftMm, downMm, upMm;
  uint32_t leftTick, downTick, seq, rng;
  /* Conditions and faults */
  float vbat;
  uint8_t squal;
  bool usb, batteryLow;
  uint16_t rightMm;             /* 32766 = nothing */
  float carriedZ;               /* > 0: held up by hand at this height */
  uint16_t handAboveMm;         /* > 0: a hand above the up sensor */
  float leftErrM;               /* added to the wall reading: a sensor fault */
} world_t;

static world_t w;
static int kalmanResets;

/* The supervisor, behind the actuator interface. */
static struct {
  bool armed, flying, spindown, locked, tumbled;
  uint32_t spindownSinceMs;
  float vx, vy, vz, yawRateDps;
  int arms;
} sup;

static uint16_t jitter(float mm) {
  w.rng = w.rng * 1664525u + 1013904223u;                    /* 0..2 mm, like a real ToF at rest */
  return (uint16_t)(mm + (float)((w.rng >> 24) % 3u));
}

static void placeDrone(float wallDistance) {
  /* The operator sets it down, level, at this distance from the wall. */
  w.x = 0.0f;
  w.y = w.wallY - wallDistance;
  w.z = w.vx = w.vy = w.vz = 0.0f;
  w.yawDeg = w.rollDeg = 0.0f;
}

static void worldInit(void) {
  memset(&w, 0, sizeof(w));
  w.wallY = 10.0f;
  placeDrone(1.2f);
  w.vbat = 3.95f;
  w.squal = 110;
  w.rightMm = 32766;
  w.leftMm = 1200;
  w.downMm = 15;
  w.upMm = 2400;
  w.leftTick = simMs - 30;
  w.downTick = simMs - 15;
}

static void worldPublish(void) {
  const uint32_t t = simMs;
  if (t % 100 == 70) {                                       /* Multi-ranger, 10 Hz */
    w.leftMm = jitter((w.wallY - w.y + w.leftErrM) * 1000.0f);
    w.upMm = w.handAboveMm ? w.handAboveMm : jitter(2400.0f - w.z * 1000.0f);
    w.leftTick = t;
  }
  if (t % 25 == 10) {                                        /* Flow deck ToF, 40 Hz */
    w.downMm = jitter(w.z * 1000.0f + 15.0f);
    w.downTick = t;
  }
}

static void worldStep(void) {
  const float dt = 0.005f;
  float tx = 0.0f, ty = 0.0f, tz = -1.5f;                     /* motors off: it drops */
  const bool motorsRun = sup.armed && sup.flying && !sup.locked;
  if (motorsRun) {
    const float c = cosf(w.yawDeg * DEG), s = sinf(w.yawDeg * DEG);
    tx = sup.vx * c - sup.vy * s;
    ty = sup.vx * s + sup.vy * c;
    tz = sup.vz;
    w.yawDeg += sup.yawRateDps * dt;
  }
  w.vx += (tx - w.vx) * dt / 0.15f;
  w.vy += (ty - w.vy) * dt / 0.15f;
  w.vz += (tz - w.vz) * dt / 0.15f;
  w.x += w.vx * dt;
  w.y += w.vy * dt;
  w.z += w.vz * dt;
  if (w.carriedZ > 0.0f && !motorsRun) {
    w.z = w.carriedZ;
    w.vx = w.vy = w.vz = 0.0f;
  }
  if (w.z <= 0.0f) {
    w.z = 0.0f;
    if (w.vz < 0.0f) {
      w.vz = 0.0f;
    }
    w.vx = w.vy = 0.0f;
  }
  simMs += 5;
  worldPublish();
}

/* ------------------------------------------------------------------------ */
/* Behind the app's interfaces                                               */
/* ------------------------------------------------------------------------ */

static ahoverSnapshot_t snapNow;
void ahoverSensorsInit(void) {}
bool ahoverSensorsIdsOk(void) { return true; }
bool ahoverSensorsReady(void) { return true; }
void ahoverSensorsGetSnapshot(ahoverSnapshot_t* snap) { *snap = snapNow; }
void ahoverSensorsGetRangeStat(int dir, ahoverRangeStat_t* out) { (void)dir; memset(out, 0, sizeof(*out)); }
void ahoverSensorsResetRangeStats(void) {}

static int summaryStores;
void ahoverSummaryLoad(void) {}
void ahoverSummaryFlightStart(float refX0, float refY0) { (void)refX0; (void)refY0; }
void ahoverSummaryUpdate(const ahoverSnapshot_t* s) { (void)s; }
void ahoverSummarySetResult(uint8_t verdict, uint8_t finalMode, float minWallM, float minFloorM) {
  (void)verdict; (void)finalMode; (void)minWallM; (void)minFloorM;
}
void ahoverSummaryStore(uint8_t finalState, uint8_t finalReason, uint16_t records, uint32_t airMs) {
  (void)finalState; (void)finalReason; (void)records; (void)airMs;
  summaryStores++;
}

static ahoverLedPattern_t ledNow;
void ahoverLedInit(void) {}
void ahoverLedShow(ahoverLedPattern_t pattern) { ledNow = pattern; }

const char* ahoverActuatorName(void) { return "host test (model supervisor)"; }
void ahoverActuatorPeriodic(uint32_t nowMsArg) {
  if (sup.spindown && (uint32_t)(nowMsArg - sup.spindownSinceMs) >= 2000u) {
    sup.spindown = false;
  }
}
void ahoverActuatorGetStatus(ahoverSystemStatus_t* sys) {
  sys->canArm = !sup.locked && !sup.tumbled;
  sys->armed = sup.armed;
  sys->canFly = sup.armed && !sup.locked;
  sys->isFlying = sup.flying || sup.spindown;
  sys->tumbled = sup.tumbled;
  sys->locked = sup.locked;
  sys->crashed = false;
}
bool ahoverActuatorArm(void) {
  if (sup.locked || sup.tumbled) {
    return false;
  }
  sup.armed = true;
  sup.arms++;
  return true;
}
bool ahoverActuatorDisarm(void) {
  if (sup.flying || sup.spindown) {
    return false;
  }
  sup.armed = false;
  return true;
}
void ahoverActuatorHoldDisarmed(void) {
  if (!sup.flying && !sup.spindown) {
    sup.armed = false;
  }
}
void ahoverActuatorSetVelocity(float vx, float vy, float vz, float yawRateDps) {
  if (!sup.armed || sup.locked) {
    return;
  }
  sup.flying = true;
  sup.spindown = false;
  sup.vx = vx;
  sup.vy = vy;
  sup.vz = vz;
  sup.yawRateDps = yawRateDps;
}
void ahoverActuatorMotorsOff(void) {
  if (sup.flying) {
    sup.flying = false;
    sup.spindown = true;
    sup.spindownSinceMs = simMs;
  }
  sup.vx = sup.vy = sup.vz = sup.yawRateDps = 0.0f;
}
void ahoverActuatorRelease(void) {}

/* The supervisor's own emergency stop (CRTP 0x91 0x03): the app is not
 * involved. Motors off at once, locked until the drone is power-cycled. */
static void emergencyStop(void) {
  sup.locked = true;
  sup.flying = sup.spindown = false;
  sup.armed = false;
}

/* Parameters the flight task resolves. */
enum { PID_DECK_FLOW = 1, PID_DECK_MR, PID_KALMAN_RESET, PID_LAND };
paramVarId_t paramGetVarId(const char* group, const char* name) {
  paramVarId_t v = { 0xffffu, 0 };
  if (!strcmp(group, "deck") && !strcmp(name, "bcFlow2"))          { v.id = PID_DECK_FLOW; }
  if (!strcmp(group, "deck") && !strcmp(name, "bcMultiranger"))    { v.id = PID_DECK_MR; }
  if (!strcmp(group, "kalman") && !strcmp(name, "resetEstimation")) { v.id = PID_KALMAN_RESET; }
  if (!strcmp(group, "ahover") && !strcmp(name, "land"))           { v.id = PID_LAND; }
  return v;
}
unsigned int paramGetUint(paramVarId_t id) {
  return (id.id == PID_DECK_FLOW || id.id == PID_DECK_MR) ? 1u : 0u;
}
void paramSetInt(paramVarId_t id, int value) {
  if (id.id == PID_KALMAN_RESET && value) {
    w.originX = w.x;
    w.originY = w.y;
    kalmanResets++;
  } else if (id.id == PID_LAND) {
    ahoverParams.land = (uint8_t)value;
  }
}

/* The onboard log's memory, as a client reads it. */
static const MemoryHandlerDef_t* logMemory;
void memoryRegisterHandler(const MemoryHandlerDef_t* handlerDef) { logMemory = handlerDef; }

static ahoverLogHeader_t logHeader(void) {
  ahoverLogHeader_t h;
  memset(&h, 0, sizeof(h));
  uint8_t buf[sizeof(h)];
  if (logMemory && logMemory->read(0, 0, sizeof(buf), buf)) {
    memcpy(&h, buf, sizeof(h));
  }
  return h;
}

/* The app channel: packets in through the link task's handler, replies kept. */
static uint8_t replyBuf[APPCHANNEL_MTU];
static size_t replyLen;
size_t appchannelReceiveDataPacket(void* buffer, size_t maxLength, int timeoutMs) {
  (void)buffer; (void)maxLength; (void)timeoutMs;
  return 0;
}
int appchannelSendDataPacket(void* data, size_t length) {
  memcpy(replyBuf, data, length);
  replyLen = length;
  return 1;
}

/* ------------------------------------------------------------------------ */
/* Running it                                                                */
/* ------------------------------------------------------------------------ */

static bool flightStalled;           /* the flight task does not run (the sensor task does) */
static char trace[600];              /* the app states visited */
static uint8_t traceLast = 0xFF;

static void traceReset(void) {
  trace[0] = 0;
  traceLast = 0xFF;
}

/* One sensor sample: the sensor task (snapshot, watchdog), then the flight task. */
static void runSample(void) {
  for (int i = 0; i < 20; i++) {
    worldStep();
  }
  ahoverSnapshot_t s;
  memset(&s, 0, sizeof(s));
  s.timeMs = simMs;
  s.seq = ++w.seq;
  const uint16_t mm[AHOVER_RANGE_COUNT] = { 32766, 32766, w.leftMm, w.rightMm, w.upMm, w.downMm };
  for (int i = 0; i < AHOVER_RANGE_COUNT; i++) {
    s.rangeMm[i] = mm[i];
    s.rangeUpdateMs[i] = w.leftTick;
    if (ahoverRangeRawIsValid(mm[i])) {
      s.rangeValid |= (uint8_t)(1u << i);
    }
  }
  s.rangeUpdateMs[AHOVER_RANGE_DOWN] = w.downTick;
  s.x = w.x - w.originX;
  s.y = w.y - w.originY;
  s.z = w.z;
  s.vx = w.vx;
  s.vy = w.vy;
  s.vz = w.vz;
  s.roll = w.rollDeg;
  s.yaw = w.yawDeg;
  s.varPX = s.varPY = s.varPZ = 0.0001f;
  s.varZ = 0.0002f;
  s.estimateFinite = true;
  s.flowSqual = w.squal;
  s.vbat = w.vbat;
  s.usbPower = w.usb;
  s.batteryLow = w.batteryLow;
  snapNow = s;

  ahoverWatchdogCheck(&s);
  if (!flightStalled) {
    flightTaskCycle();
  }
  if (state != traceLast) {
    traceLast = state;
    if (strlen(trace) + 12 < sizeof(trace)) {
      strcat(trace, trace[0] ? " " : "");
      strcat(trace, ahoverStateName(state));
    }
  }
}

static void runFor(float seconds) {
  const int n = (int)(seconds * 10.0f + 0.5f);
  for (int k = 0; k < n; k++) {
    runSample();
  }
}

static bool runUntilState(uint8_t wanted, float maxSeconds) {
  const int n = (int)(maxSeconds * 10.0f + 0.5f);
  for (int k = 0; k < n && state != wanted; k++) {
    runSample();
  }
  return state == wanted;
}

static bool runUntilMode(insp_mode_t wanted, float maxSeconds) {
  const int n = (int)(maxSeconds * 10.0f + 0.5f);
  for (int k = 0; k < n && !(state == AHOVER_STATE_FLIGHT && flight.drone.mode == wanted); k++) {
    runSample();
  }
  return state == AHOVER_STATE_FLIGHT && flight.drone.mode == wanted;
}

/* ---- the client's side of the link ---- */

static size_t sendApp(const uint8_t* packet, size_t n) {
  uint8_t tx[APPCHANNEL_MTU];
  replyLen = 0;
  handlePacket(packet, n, tx);
  return replyLen;
}

static ahoverStatus_t readStatus(void) {
  const uint8_t packet[] = { AHOVER_PROTO_MAGIC, AHOVER_PROTO_CMD_STATUS };
  ahoverStatus_t st;
  memset(&st, 0, sizeof(st));
  const size_t n = sendApp(packet, sizeof(packet));
  CHECK(ahoverProtoDecodeStatus(replyBuf, n, &st));
  return st;
}

static ahoverStartReply_t sendStart(uint8_t token, uint8_t nonce) {
  const uint8_t packet[] = { AHOVER_PROTO_MAGIC, AHOVER_PROTO_CMD_START, token, nonce };
  ahoverStartReply_t r;
  memset(&r, 0, sizeof(r));
  const size_t n = sendApp(packet, sizeof(packet));
  CHECK(ahoverProtoDecodeStartReply(replyBuf, n, &r));
  CHECK_EQ(r.nonce, nonce);
  return r;
}

/* What `s` in ahover_ble.py monitor does: the token of the status on the
 * screen, a new nonce. */
static uint8_t nextNonce = 1;
static ahoverStartReply_t pressS(void) {
  const ahoverStatus_t st = readStatus();
  return sendStart(st.token, nextNonce++);
}

static void sendLand(void) {
  const uint8_t packet[] = { AHOVER_PROTO_MAGIC, AHOVER_PROTO_CMD_LAND };
  CHECK_EQ(sendApp(packet, sizeof(packet)), 3);
}

static void writeSample(const char* path, const uint8_t* payload, size_t n) {
  FILE* fp = fopen(path, "wb");
  if (fp) {
    const uint8_t header = 0xD2;                             /* as the nRF51 notifies it */
    fwrite(&header, 1, 1, fp);
    fwrite(payload, 1, n, fp);
    fclose(fp);
  }
}

static void boot(void) {
  worldInit();
  memset(&sup, 0, sizeof(sup));
  ahoverHalParamsDefault(&ahoverInspParams);                 /* as appInit() */
  ahoverInspParams.missionS = 3.0f;                          /* short missions; cruise 0 (default) */
  ahoverDatalogInit();
  flightTaskSetup();
  traceReset();
}

/* Everything that must hold in IDLE between missions. */
static void checkIdleAndReset(void) {
  CHECK_EQ(state, AHOVER_STATE_IDLE);
  CHECK(!flight.landRequested && !flight.coreLanded && flight.reason == AHOVER_REASON_NONE);
  CHECK(!flight.watch.airborneSeen && !flight.watch.doneSeen && !flight.watch.clearanceSeen);
  CHECK(!ahoverContractsViolated(&flight.contracts) && ahoverContractsOutliers(&flight.contracts) == 0);
  CHECK(flight.contracts.lat.pipeMaxMs == 0 && flight.contracts.lat.e2eMaxMs[AHOVER_CH_WALL] == 0);
  CHECK(!flight.monitor.hasPrev && !flight.monitor.active[AHOVER_MON_HORIZONTAL]);
  CHECK(!coreFlying && !a9Reported && !landingReported && !watchdogOwned);
  CHECK_EQ(ahoverTlm.airMs, 0);
  CHECK_EQ(pfPhase, PF_COUNTDOWN);
  CHECK(!sup.armed && !sup.flying && !sup.spindown);
  CHECK(!ahoverWatchdogTripped());
  CHECK(!ahoverDatalogIsRecording());                        /* the mission's log is frozen ... */
  CHECK(!sessionStopPending);
}

/* From IDLE: s, and the whole mission back to IDLE. Returns the start reply. */
static ahoverStartReply_t flyMission(float maxSeconds) {
  traceReset();
  const ahoverStartReply_t r = pressS();
  CHECK_EQ(r.result, AHOVER_START_ACCEPTED);
  CHECK(runUntilState(AHOVER_STATE_DONE, maxSeconds));
  CHECK(runUntilState(AHOVER_STATE_IDLE, 3.0f));
  return r;
}

/* ------------------------------------------------------------------------ */
/* Scenarios                                                                 */
/* ------------------------------------------------------------------------ */

static void testBootToIdle(void) {
  printf("boot: INIT -> IDLE, a start token, READY\n");
  CHECK(runUntilState(AHOVER_STATE_IDLE, 15.0f));
  runFor(0.3f);
  const ahoverStatus_t st = readStatus();
  CHECK_EQ(st.state, AHOVER_STATE_IDLE);
  CHECK(st.token != 0 && st.token == starter.token);
  CHECK(st.flags & AHOVER_STATUS_READY);
  CHECK(st.flags & AHOVER_STATUS_FLIGHT_BUILD);
  CHECK_EQ(st.pfFailed, 0);
  CHECK_EQ(ledNow, AHOVER_LED_READY);
  CHECK(consoleSaid("waiting for a start command") && consoleSaid("READY: all start checks pass"));
  CHECK(!ahoverDatalogIsRecording() && ahoverDatalogCount() == 0);   /* nothing started by itself */
  writeSample("build/sample_status_idle.bin", replyBuf, replyLen);
}

/* A START refused for a preflight condition: the right check named, nothing
 * else happening; with the condition gone, READY again. */
static void refusedFor(const char* what, uint32_t expectBits, void (*set)(bool on)) {
  set(true);
  runFor(1.5f);
  const uint8_t tokenBefore = starter.token;
  const int armsBefore = sup.arms;
  const uint32_t sessionBefore = logHeader().sessionStartMs;
  const ahoverStatus_t st = readStatus();
  CHECK(!(st.flags & AHOVER_STATUS_READY));
  CHECK((st.pfFailed & expectBits) == expectBits);
  CHECK_EQ(ledNow, AHOVER_LED_BLOCKED);
  consoleClear();
  const ahoverStartReply_t r = sendStart(st.token, nextNonce++);
  if (r.result != AHOVER_START_CHECKS || (r.failed & expectBits) != expectBits) {
    printf("  (%s: result %u failed 0x%05lx)\n", what, r.result, (unsigned long)r.failed);
  }
  CHECK_EQ(r.result, AHOVER_START_CHECKS);
  CHECK_EQ(r.failed & expectBits, expectBits);
  CHECK_EQ(r.state, AHOVER_STATE_IDLE);
  CHECK(consoleSaid("START refused"));
  runFor(0.5f);
  CHECK_EQ(state, AHOVER_STATE_IDLE);                         /* nothing started ... */
  CHECK_EQ(sup.arms, armsBefore);
  CHECK_EQ(kalmanResets, 0);
  CHECK_EQ(logHeader().sessionStartMs, sessionBefore);       /* ... not even a log session */
  CHECK_EQ(starter.token, tokenBefore);                      /* a refusal does not use the token */
  set(false);
  runFor(1.5f);
  CHECK(readStatus().flags & AHOVER_STATUS_READY);
}

static void setUsb(bool on)       { w.usb = on; }
static void setBattery(bool on)   { w.vbat = on ? 3.60f : 3.95f; }
static void setTilt(bool on)      { w.rollDeg = on ? 8.0f : 0.0f; }
static void setObstacle(bool on)  { w.rightMm = on ? 200 : 32766; }
static void setCarried(bool on)   { w.carriedZ = on ? 0.4f : 0.0f; }
static void setStreaming(bool on) { commanderPriority = on ? COMMANDER_PRIORITY_CRTP : COMMANDER_PRIORITY_DISABLE; }
static void setTumbled(bool on)   { sup.tumbled = on; }
static void setBadConfig(bool on) { ahoverInspParams.tkoffH = on ? 0.5f : 0.8f; }   /* below the floor's D_FREE */
static void setUsbAndBattery(bool on) { setUsb(on); setBattery(on); }

static void testRefusedChecks(void) {
  printf("START refused while a preflight condition fails\n");
  refusedFor("USB power (flight image)", AHOVER_PF_USB, setUsb);
  refusedFor("battery", AHOVER_PF_BATTERY, setBattery);
  refusedFor("not level", AHOVER_PF_LEVEL, setTilt);
  refusedFor("obstacle", AHOVER_PF_CLEAR_HORIZONTAL, setObstacle);
  refusedFor("held up", AHOVER_PF_ON_GROUND, setCarried);
  refusedFor("external setpoints", AHOVER_PF_COMMANDER, setStreaming);
  refusedFor("supervisor tumbled", AHOVER_PF_SUPERVISOR, setTumbled);
  refusedFor("parameters inconsistent", AHOVER_PF_CONFIG, setBadConfig);
  refusedFor("two at once", AHOVER_PF_USB | AHOVER_PF_BATTERY, setUsbAndBattery);
}

static void testRefusedTokenAndState(void) {
  printf("START refused: stale token; and in PREFLIGHT, FLIGHT, TOUCHDOWN, DONE\n");
  runFor(0.5f);
  const uint8_t token = readStatus().token;
  /* A token that is not this period's, e.g. read before the drone last went
   * back to IDLE, or made up. */
  CHECK_EQ(sendStart((uint8_t)(token + 7), nextNonce++).result, AHOVER_START_TOKEN);
  CHECK_EQ(sendStart(0, nextNonce++).result, AHOVER_START_TOKEN);
  runFor(0.5f);
  CHECK_EQ(state, AHOVER_STATE_IDLE);
  CHECK_EQ(kalmanResets, 0);

  /* Now a real start, and the command in every state of the mission after it. */
  traceReset();
  const ahoverStatus_t st0 = readStatus();
  const uint8_t nonce0 = nextNonce++;
  const ahoverStartReply_t first = sendStart(st0.token, nonce0);
  CHECK_EQ(first.result, AHOVER_START_ACCEPTED);
  CHECK_EQ(state, AHOVER_STATE_PREFLIGHT);
  CHECK_EQ(ledNow, AHOVER_LED_COUNTDOWN);
  const uint8_t states[] = { AHOVER_STATE_PREFLIGHT, AHOVER_STATE_FLIGHT, AHOVER_STATE_TOUCHDOWN,
                             AHOVER_STATE_DONE };
  for (size_t i = 0; i < sizeof(states); i++) {
    CHECK(runUntilState(states[i], 25.0f));
    const ahoverStartReply_t r = pressS();
    CHECK_EQ(r.result, AHOVER_START_STATE);
    CHECK_EQ(r.state, states[i]);
  }
  CHECK(runUntilState(AHOVER_STATE_IDLE, 3.0f));
  CHECK_EQ(sup.arms, 1);                                     /* one mission, however often s was pressed */
  CHECK_EQ(kalmanResets, 1);
  CHECK(strcmp(trace, "PREFLIGHT FLIGHT TOUCHDOWN DONE IDLE") == 0);
  if (strcmp(trace, "PREFLIGHT FLIGHT TOUCHDOWN DONE IDLE") != 0) {
    printf("  trace: %s\n", trace);
  }
  checkIdleAndReset();

  /* The press that started it, arriving again now (a very late duplicate):
   * it has left the short memory of repeats, so it is decided afresh, and
   * its token is long spent. Nothing starts. */
  const ahoverStatus_t idle = readStatus();
  CHECK(idle.token != st0.token && idle.token != first.token);   /* a new period, a new token */
  CHECK_EQ(sendStart(st0.token, nonce0).result, AHOVER_START_TOKEN);
  runFor(0.3f);
  CHECK_EQ(state, AHOVER_STATE_IDLE);
}

static void testMissionsInARow(void) {
  printf("missions in a row over one link: mission, DONE, reset, IDLE, the next\n");
  const int arms0 = sup.arms, resets0 = kalmanResets, stores0 = summaryStores;
  const uint16_t missions0 = missionCount;
  uint32_t lastSession = 0;
  for (int k = 0; k < 3; k++) {
    placeDrone(1.2f);
    runFor(1.5f);
    const uint8_t tokenBefore = readStatus().token;
    consoleClear();
    const ahoverStartReply_t r = flyMission(40.0f);
    CHECK(r.token != tokenBefore);
    CHECK(strcmp(trace, "PREFLIGHT FLIGHT TOUCHDOWN DONE IDLE") == 0);
    if (strcmp(trace, "PREFLIGHT FLIGHT TOUCHDOWN DONE IDLE") != 0) {
      printf("  trace: %s\n", trace);
    }
    CHECK_EQ(reason, AHOVER_REASON_MISSION_TIME);            /* the last landing's reason stays readable */
    CHECK_EQ(ahoverInsp.verdict, AHOVER_VERDICT_INCOMPLETE); /* cruise 0: the end is never reached */
    CHECK_EQ(ahoverInsp.monW | ahoverInsp.monF, 0);
    CHECK(consoleSaid("START accepted: mission") && consoleSaid("finished"));
    checkIdleAndReset();
    /* The log holds this mission, frozen, and the next start begins a new one. */
    const ahoverLogHeader_t h = logHeader();
    CHECK(h.recording == 0 && h.count > 100 && h.finalState == AHOVER_STATE_DONE);
    CHECK(h.sessionStartMs > lastSession);
    lastSession = h.sessionStartMs;
    CHECK(w.z < 0.05f);
    runFor(0.2f);                                             /* IDLE's first cycle runs the checks */
    CHECK(readStatus().flags & AHOVER_STATUS_READY);
    CHECK_EQ(ledNow, AHOVER_LED_READY);
  }
  CHECK_EQ(sup.arms - arms0, 3);
  CHECK_EQ(kalmanResets - resets0, 3);                       /* each mission re-zeroes the estimate */
  CHECK_EQ(summaryStores - stores0, 3);
  CHECK_EQ(missionCount - missions0, 3);
}

static void testContractsAcrossMissions(void) {
  printf("contract responses across missions: accuracy violation, A9 refusal, then clean missions\n");
  /* A wall sensor that goes wrong during the mission: the platform's accuracy
   * contract holds that step's output and lands. */
  placeDrone(1.2f);
  runFor(1.5f);
  traceReset();
  CHECK_EQ(pressS().result, AHOVER_START_ACCEPTED);
  CHECK(runUntilMode(INSP_MODE_GOVERNED, 20.0f));
  runFor(1.0f);
  w.leftErrM = 0.6f;
  CHECK(runUntilState(AHOVER_STATE_DONE, 25.0f));
  CHECK_EQ(reason, AHOVER_REASON_CONTRACT_ACCURACY);
  CHECK_EQ(ahoverInsp.verdict, AHOVER_VERDICT_FAIL);
  CHECK(ahoverInsp.monW & AHOVER_MONBIT_ACCURACY);
  w.leftErrM = 0.0f;                                          /* fixed on the ground */
  CHECK(runUntilState(AHOVER_STATE_IDLE, 3.0f));
  checkIdleAndReset();                                        /* the latched contract is gone */

  /* The next mission starts clean: nothing latched from the last one. */
  placeDrone(1.2f);
  runFor(1.5f);
  flyMission(40.0f);
  CHECK_EQ(reason, AHOVER_REASON_MISSION_TIME);
  CHECK_EQ(ahoverInsp.verdict, AHOVER_VERDICT_INCOMPLETE);
  CHECK_EQ(ahoverInsp.monW | ahoverInsp.monF, 0);

  /* A9: placed too close to the wall. The core refuses governed flight and lands. */
  placeDrone(0.4f);
  runFor(1.5f);
  flyMission(40.0f);
  CHECK_EQ(reason, AHOVER_REASON_CONTRACT_A9);
  CHECK_EQ(ahoverInsp.verdict, AHOVER_VERDICT_ASSUMPTION);
  checkIdleAndReset();

  placeDrone(1.2f);
  runFor(1.5f);
  flyMission(40.0f);
  CHECK_EQ(reason, AHOVER_REASON_MISSION_TIME);
  CHECK_EQ(ahoverInsp.verdict, AHOVER_VERDICT_INCOMPLETE);
}

static void testSupervisorySubmode(void) {
  printf("supervisory submode: transitions and triggers on the console and in the telemetry\n");
  placeDrone(1.2f);
  runFor(1.5f);
  ahoverInspParams.cruise = 0.2f;
  ahoverInspParams.missionS = 8.0f;
  CHECK_EQ(pressS().result, AHOVER_START_ACCEPTED);
  CHECK(runUntilMode(INSP_MODE_GOVERNED, 20.0f));
  runFor(3.0f);                                               /* past the G6 transient at the start */
  consoleClear();
  CHECK_EQ(ahoverInsp.supBits, 0);
  CHECK(fabsf(ahoverInsp.vx - 0.2f) < 1e-6f && !consoleSaid("submode:"));
  w.vbat = 3.50f;                                             /* the battery is not supervised */
  runFor(0.5f);
  CHECK(ahoverInsp.supBits == 0 && !consoleSaid("submode:"));
  w.squal = 33;                                               /* between q_min 30 and 1.20 x q_min 36 */
  runFor(0.1f);
  CHECK_EQ(ahoverInsp.supBits, AHOVER_SUP_ACTIVE | AHOVER_SUP_BIT(A6_FLOW));
  CHECK(fabsf(ahoverInsp.vx - 0.1f) < 1e-6f && fabsf(sup.vx - 0.1f) < 1e-6f);   /* what the commander got */
  CHECK(consoleSaid("submode: NORMAL -> SUPERVISORY") && consoleSaid("A6 flow quality") && !consoleSaid("G9 wall"));
  w.squal = 110;
  runFor(1.9f);
  CHECK(!consoleSaid("submode: SUPERVISORY -> NORMAL"));
  runFor(0.1f);
  CHECK(consoleSaid("submode: SUPERVISORY -> NORMAL"));
  CHECK(ahoverInsp.supBits == 0 && fabsf(sup.vx - 0.2f) < 1e-6f);
  CHECK(runUntilState(AHOVER_STATE_IDLE, 40.0f));
  CHECK_EQ(reason, AHOVER_REASON_MISSION_TIME);
  CHECK_EQ(ahoverInsp.supCnt, 2);
  CHECK(consoleSaid("supervisory submode entered 2 time(s)"));
  checkIdleAndReset();
  CHECK_EQ(ahoverSupervisorBits(&flight.contracts.sup), 0);   /* nothing for the next mission to inherit */
  w.vbat = 3.95f;
  ahoverInspParams.cruise = AHOVER_DEFAULT_CRUISE_MPS;
  ahoverInspParams.missionS = 3.0f;
}

static void testCancelAndOperatorLand(void) {
  printf("cancel during the countdown (Bluetooth land, hand above); operator land in flight\n");
  placeDrone(1.2f);
  runFor(1.5f);
  const ahoverStatus_t before = readStatus();
  const uint8_t nonce = nextNonce++;
  const ahoverStartReply_t r = sendStart(before.token, nonce);
  CHECK_EQ(r.result, AHOVER_START_ACCEPTED);
  runFor(1.0f);
  CHECK_EQ(state, AHOVER_STATE_PREFLIGHT);
  sendLand();
  runFor(0.2f);
  CHECK_EQ(state, AHOVER_STATE_IDLE);
  CHECK_EQ(reason, AHOVER_REASON_OPERATOR_CANCEL);
  CHECK(!sup.armed);
  /* The same press repeated: its old answer, nothing starts. The token it
   * carried is spent, so a new press with it is refused. */
  CHECK_EQ(sendStart(before.token, nonce).result, AHOVER_START_ACCEPTED);
  runFor(0.3f);
  CHECK_EQ(state, AHOVER_STATE_IDLE);
  CHECK_EQ(sendStart(before.token, nextNonce++).result, AHOVER_START_TOKEN);
  CHECK_EQ(state, AHOVER_STATE_IDLE);
  runFor(2.5f);                                               /* the aborted session's log tail */

  /* A hand held over the drone during the countdown cancels too. */
  CHECK_EQ(pressS().result, AHOVER_START_ACCEPTED);
  runFor(1.0f);
  w.handAboveMm = 100;
  runFor(0.6f);
  w.handAboveMm = 0;
  CHECK_EQ(state, AHOVER_STATE_IDLE);
  CHECK_EQ(reason, AHOVER_REASON_OPERATOR_CANCEL);
  runFor(2.5f);

  /* In flight, the Bluetooth LAND lands through the core; then the next mission. */
  CHECK_EQ(pressS().result, AHOVER_START_ACCEPTED);
  CHECK(runUntilMode(INSP_MODE_GOVERNED, 20.0f));
  sendLand();
  CHECK(runUntilState(AHOVER_STATE_DONE, 20.0f));
  CHECK_EQ(reason, AHOVER_REASON_OPERATOR_LAND);
  CHECK(runUntilState(AHOVER_STATE_IDLE, 3.0f));
  checkIdleAndReset();
  placeDrone(1.2f);
  runFor(1.5f);
  flyMission(40.0f);
  CHECK_EQ(reason, AHOVER_REASON_MISSION_TIME);
}

static void testUndecidedNeverLate(void) {
  printf("a START the flight task cannot decide in time: PENDING, then refused, never acted on late\n");
  runFor(1.5f);
  const ahoverStatus_t st = readStatus();
  flightStalled = true;                                       /* the flight task does not run */
  const uint8_t nonce = nextNonce++;
  const ahoverStartReply_t r = sendStart(st.token, nonce);
  CHECK_EQ(r.result, AHOVER_START_PENDING);
  flightStalled = false;
  runFor(1.0f);
  CHECK_EQ(state, AHOVER_STATE_IDLE);                         /* it expired: no late start */
  CHECK_EQ(sendStart(st.token, nonce).result, AHOVER_START_EXPIRED);
  CHECK_EQ(state, AHOVER_STATE_IDLE);
  CHECK_EQ(pressS().result, AHOVER_START_ACCEPTED);           /* a new press works */
  runFor(0.5f);
  sendLand();
  runFor(2.5f);
  CHECK_EQ(state, AHOVER_STATE_IDLE);
}

static void testWatchdogAcrossMissions(void) {
  printf("flight task stalls in a mission: failsafe landing; the next mission flies normally\n");
  placeDrone(1.2f);
  runFor(1.5f);
  CHECK_EQ(pressS().result, AHOVER_START_ACCEPTED);
  CHECK(runUntilMode(INSP_MODE_GOVERNED, 20.0f));
  flightStalled = true;
  runFor(0.6f);                                               /* > AHOVER_WATCHDOG_STALL_MS */
  CHECK(ahoverWatchdogTripped());
  flightStalled = false;
  CHECK(runUntilState(AHOVER_STATE_DONE, 25.0f));
  CHECK_EQ(reason, AHOVER_REASON_WATCHDOG_LAND);
  CHECK(runUntilState(AHOVER_STATE_IDLE, 3.0f));
  checkIdleAndReset();                                        /* the watchdog is re-armed */
  placeDrone(1.2f);
  runFor(1.5f);
  flyMission(40.0f);
  CHECK_EQ(reason, AHOVER_REASON_MISSION_TIME);
}

/* ---- emergency stop: latched until a power-cycle, so each in its own child ---- */

static void estopInFlightAfterAMission(void) {
  printf("emergency stop in the second mission: FAULT, motors off, every START refused\n");
  placeDrone(1.2f);
  runFor(1.5f);
  flyMission(40.0f);
  CHECK_EQ(reason, AHOVER_REASON_MISSION_TIME);
  placeDrone(1.2f);
  runFor(1.5f);
  CHECK_EQ(pressS().result, AHOVER_START_ACCEPTED);
  CHECK(runUntilMode(INSP_MODE_GOVERNED, 20.0f));
  emergencyStop();
  runFor(0.2f);
  CHECK_EQ(state, AHOVER_STATE_FAULT);
  CHECK_EQ(reason, AHOVER_REASON_SUPERVISOR_FAULT);
  CHECK(!sup.flying);
  CHECK(runUntilState(AHOVER_STATE_IDLE, 15.0f) == false);    /* FAULT stays: no return to IDLE */
  CHECK(w.z < 0.01f);
  const ahoverStartReply_t r = pressS();
  CHECK_EQ(r.result, AHOVER_START_STATE);
  CHECK_EQ(r.state, AHOVER_STATE_FAULT);
  CHECK_EQ(ledNow, AHOVER_LED_FAULT);
}

static void estopInCountdown(void) {
  printf("emergency stop during the countdown: start aborted, START refused (supervisor)\n");
  CHECK_EQ(pressS().result, AHOVER_START_ACCEPTED);
  runFor(1.0f);
  emergencyStop();
  runFor(0.3f);
  CHECK_EQ(state, AHOVER_STATE_IDLE);
  CHECK_EQ(reason, AHOVER_REASON_SUPERVISOR_NOT_READY);
  runFor(3.0f);
  const ahoverStartReply_t r = pressS();
  CHECK_EQ(r.result, AHOVER_START_CHECKS);
  CHECK(r.failed & AHOVER_PF_SUPERVISOR);
  runFor(1.0f);
  CHECK_EQ(state, AHOVER_STATE_IDLE);
  CHECK_EQ(sup.arms, 0);
}

static void estopInIdle(void) {
  printf("emergency stop while waiting: START refused (supervisor locked)\n");
  emergencyStop();
  runFor(0.5f);
  CHECK(!(readStatus().flags & AHOVER_STATUS_READY));
  const ahoverStartReply_t r = pressS();
  CHECK_EQ(r.result, AHOVER_START_CHECKS);
  CHECK(r.failed & AHOVER_PF_SUPERVISOR);
  CHECK_EQ(state, AHOVER_STATE_IDLE);
}

/* Run @p fn in a child process forked from the current state: a power-cycle
 * for whatever it latches. Its counts come back through a pipe. */
static void isolated(void (*fn)(void)) {
  fflush(stdout);
  int fd[2];
  if (pipe(fd) != 0) {
    failures++;
    return;
  }
  const pid_t pid = fork();
  if (pid == 0) {
    close(fd[0]);
    checks = failures = 0;
    fn();
    const int counts[2] = { checks, failures };
    fflush(stdout);
    if (write(fd[1], counts, sizeof(counts)) != (ssize_t)sizeof(counts)) {
      _exit(2);
    }
    _exit(0);
  }
  close(fd[1]);
  int counts[2] = { 0, 1 };
  const ssize_t got = read(fd[0], counts, sizeof(counts));
  close(fd[0]);
  int status = 0;
  waitpid(pid, &status, 0);
  if (got != (ssize_t)sizeof(counts) || !WIFEXITED(status) || WEXITSTATUS(status) != 0) {
    printf("  FAIL: the child process did not finish\n");
    counts[1]++;
  }
  checks += counts[0];
  failures += counts[1];
}

int main(void) {
  verbose = getenv("AHOVER_TEST_VERBOSE") != NULL;
  boot();
  testBootToIdle();

  /* Each from this freshly booted state, in its own process. */
  isolated(estopInIdle);
  isolated(estopInCountdown);
  isolated(estopInFlightAfterAMission);

  testRefusedChecks();
  testRefusedTokenAndState();
  testMissionsInARow();
  testContractsAcrossMissions();
  testSupervisorySubmode();
  testCancelAndOperatorLand();
  testUndecidedNeverLate();
  testWatchdogAcrossMissions();

  /* An accepted reply, from a real exchange, for the Python decoder. */
  runFor(1.5f);
  placeDrone(1.2f);
  runFor(1.5f);
  const ahoverStartReply_t r = pressS();
  CHECK_EQ(r.result, AHOVER_START_ACCEPTED);
  writeSample("build/sample_start_accepted.bin", replyBuf, replyLen);
  printf("%u missions started over the simulated Bluetooth link, no restart\n", (unsigned)missionCount);

  printf("%d checks, %d failures\n", checks, failures);
  return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
