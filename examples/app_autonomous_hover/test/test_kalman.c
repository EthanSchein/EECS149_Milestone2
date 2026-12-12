/**
 * test_kalman.c - The convergence criterion on the firmware's real Kalman
 * filter (kalman_core.c, mm_flow.c, mm_tof.c, unchanged), for a drone at rest
 * on the floor after a reset.
 *
 * The other tests feed the tracker invented variances. This one answers what
 * the filter's variances really do, with estimator_kalman.c's loop (1 kHz,
 * prediction at 100 Hz) and the drivers' rates (flow 100 Hz, ToF 40 Hz). What
 * varies is how many of the flow frames reach the filter: flowdeck_v1v2.c
 * drops every frame in which the sensor does not report motion (0xB0).
 *
 * It needs the CMSIS submodule; the Makefile skips it, saying so, without.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "kalman_core.h"
#include "kalman_core_params_defaults.h"
#include "mm_flow.h"
#include "mm_tof.h"

#include "../src/ahover_config.h"
#include "../src/ahover_safety.h"

static int checks, failures;
#define CHECK(cond)                                                          \
  do {                                                                       \
    checks++;                                                                \
    if (!(cond)) {                                                           \
      failures++;                                                            \
      printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);               \
    }                                                                        \
  } while (0)

void assertFail(char* exp, char* file, int line) {
  printf("firmware ASSERT %s %s:%d\n", exp, file, line);
  exit(EXIT_FAILURE);
}

static kalmanCoreData_t kf;
static const kalmanCoreParams_t kfParams = { KALMAN_CORE_DEFAULT_PARAMS_INIT };

typedef struct {
  float convergedS;             /* -1 = not within the app's timeout */
  ahoverConvCause_t cause;
  float varPX, varPZ, varZ;
} result_t;

/* Every n-th flow / ToF measurement reaches the filter; 0 = none. */
static result_t atRest(int flowEvery, int tofEvery) {
  const Axis3f acc = { .z = 9.81f };
  const Axis3f gyro = { .x = 0.0f };
  ahoverConvergence_t c;
  ahoverFusion_t f = { 0 };
  result_t r = { .convergedS = -1.0f };
  uint32_t nextPrediction = 0;
  int flowSeen = 0, tofSeen = 0;

  kalmanCoreInit(&kf, &kfParams, 0);
  ahoverConvergenceReset(&c);
  const uint32_t endMs = AHOVER_EST_RESET_SETTLE_MS + AHOVER_CONVERGE_TIMEOUT_MS;
  for (uint32_t t = 1; t <= endMs && r.convergedS < 0.0f; t++) {
    if (t >= nextPrediction) {
      Axis3f a = acc, g = gyro;
      kalmanCorePredict(&kf, &kfParams, &a, &g, t, false);
      nextPrediction = t + 10;
    }
    kalmanCoreAddProcessNoise(&kf, &kfParams, t);
    if (t % 10 == 3 && flowEvery && (++flowSeen % flowEvery) == 0) {
      const flowMeasurement_t m = { .dt = 0.01f, .stdDevX = 2.0f, .stdDevY = 2.0f };
      kalmanCoreUpdateWithFlow(&kf, &m, &gyro);
      f.flow++;
    }
    if (t % 25 == 7 && tofEvery && (++tofSeen % tofEvery) == 0) {
      tofMeasurement_t m = { .distance = 0.015f, .stdDev = 0.0025f };
      kalmanCoreUpdateWithTof(&kf, &m);
      f.tof++;
    }
    (void)kalmanCoreFinalize(&kf);

    if (t >= AHOVER_EST_RESET_SETTLE_MS && t % AHOVER_SAMPLE_PERIOD_MS == 0) {
      ahoverConvergenceAdd(&c, t, kf.P[KC_STATE_PX][KC_STATE_PX], kf.P[KC_STATE_PY][KC_STATE_PY],
                           kf.P[KC_STATE_PZ][KC_STATE_PZ]);
      if (ahoverConvergenceDone(&c, AHOVER_CONVERGE_SPREAD)) {
        r.convergedS = (float)t * 0.001f;
      }
    }
    f.elapsedMs = t;
  }
  r.cause = ahoverConvergenceDiagnose(&c, AHOVER_CONVERGE_SPREAD, &f);
  r.varPX = kf.P[KC_STATE_PX][KC_STATE_PX];
  r.varPZ = kf.P[KC_STATE_PZ][KC_STATE_PZ];
  r.varZ = kf.P[KC_STATE_Z][KC_STATE_Z];
  printf("  flow %5.1f/s  ToF %4.1f/s: ", flowEvery ? 100.0 / flowEvery : 0.0, tofEvery ? 40.0 / tofEvery : 0.0);
  if (r.convergedS > 0.0f) {
    printf("converged after %4.1f s", (double)r.convergedS);
  } else {
    printf("NOT converged (%s)", ahoverConvergenceCauseName(r.cause));
  }
  printf("; var PX %.6f PZ %.6f Z %.6f\n", (double)r.varPX, (double)r.varPZ, (double)r.varZ);
  return r;
}

/* The drone as measured: no flow frame gets through, on a floor tilted by
 * @p tiltDeg (the filter starts at level and must not turn gravity into
 * speed), with a gyro bias left over. With @p aid the app's at-rest
 * measurement arrives once per 100 ms sample, until @p armS. Returns the
 * convergence time; the horizontal speed the filter believes at armS and
 * one second later, by when the drone is in the air, in v[]. */
static float blindOnFloor(bool aid, float tiltDeg, float biasDps, float armS, float v[2]) {
  const float tilt = tiltDeg * 3.14159265f / 180.0f;
  const Axis3f acc = { .x = -9.81f * sinf(tilt), .z = 9.81f * cosf(tilt) };
  const Axis3f gyro = { .x = biasDps, .y = biasDps };          /* deg/s for the flow model ... */
  const float biasRad = biasDps * 3.14159265f / 180.0f;        /* ... rad/s for the prediction (estimator_kalman.c) */
  ahoverConvergence_t c;
  float converged = -1.0f;
  uint32_t nextPrediction = 0;
  const uint32_t armMs = (uint32_t)(armS * 1000.0f);

  kalmanCoreInit(&kf, &kfParams, 0);
  ahoverConvergenceReset(&c);
  for (uint32_t t = 1; t <= armMs + 1000; t++) {
    if (t >= nextPrediction) {
      Axis3f a = acc, g = { .x = biasRad, .y = biasRad };
      kalmanCorePredict(&kf, &kfParams, &a, &g, t, false);
      nextPrediction = t + 10;
    }
    kalmanCoreAddProcessNoise(&kf, &kfParams, t);
    if (aid && t <= armMs && t % AHOVER_SAMPLE_PERIOD_MS == 50) {
      const flowMeasurement_t m = { .dt = AHOVER_REST_FLOW_DT_S, .stdDevX = AHOVER_REST_FLOW_STD_PX,
                                    .stdDevY = AHOVER_REST_FLOW_STD_PX };
      kalmanCoreUpdateWithFlow(&kf, &m, &gyro);
    }
    if (t % 25 == 7) {
      tofMeasurement_t m = { .distance = 0.025f, .stdDev = 0.0025f };
      kalmanCoreUpdateWithTof(&kf, &m);
    }
    (void)kalmanCoreFinalize(&kf);
    if (t >= AHOVER_EST_RESET_SETTLE_MS && t % AHOVER_SAMPLE_PERIOD_MS == 0 && converged < 0.0f) {
      ahoverConvergenceAdd(&c, t, kf.P[KC_STATE_PX][KC_STATE_PX], kf.P[KC_STATE_PY][KC_STATE_PY],
                           kf.P[KC_STATE_PZ][KC_STATE_PZ]);
      if (ahoverConvergenceDone(&c, AHOVER_CONVERGE_SPREAD)) {
        converged = (float)t * 0.001f;
      }
    }
    if (t == armMs || t == armMs + 1000) {
      v[t == armMs ? 0 : 1] = hypotf(kf.S[KC_STATE_PX], kf.S[KC_STATE_PY]);
    }
  }
  printf("  blind, at-rest updates %s, tilt %.0f deg, gyro bias %.1f deg/s: converged %5.1f s, speed %.3f m/s at arming, %.3f 1 s on\n",
         aid ? "on " : "off", (double)tiltDeg, (double)biasDps, (double)converged, (double)v[0], (double)v[1]);
  return converged;
}

int main(void) {
  printf("the firmware's Kalman filter at rest on the floor, after a reset\n");

  /* Fed as designed: the criterion is met as soon as the window is full. */
  result_t r = atRest(1, 1);
  CHECK(r.convergedS > 0.0f && r.convergedS < 2.5f);
  CHECK(r.varZ < AHOVER_VARZ_MAX);

  /* One frame in ten is enough: the threshold has ample margin. */
  r = atRest(10, 1);
  CHECK(r.convergedS > 0.0f && r.convergedS < 2.5f);

  /* No flow: horizontal velocity is unobserved, its variance grows without
   * bound and no timeout would be long enough. Height is fine meanwhile, so
   * kalman.varZ does not show it. */
  r = atRest(0, 1);
  CHECK(r.convergedS < 0.0f);
  CHECK(r.cause == AHOVER_CONV_NO_FLOW);
  CHECK(r.varPX > 1.0f && r.varPZ < 0.001f && r.varZ < AHOVER_VARZ_MAX);

  /* A frame only now and then: pulled down and growing again. */
  r = atRest(200, 1);
  CHECK(r.convergedS < 0.0f);
  CHECK(r.cause == AHOVER_CONV_NO_FLOW);

  /* No ToF: the vertical velocity is the one that is not observed. */
  r = atRest(1, 0);
  CHECK(r.convergedS < 0.0f);
  CHECK(r.cause == AHOVER_CONV_NO_TOF);

  /* Blind on the floor. Without the at-rest update: never, and a speed out of
   * nothing. With it: converged in the usual time AND the speed is right. */
  float v[2];
  CHECK(blindOnFloor(false, 2.0f, 0.1f, 10.0f, v) < 0.0f);
  CHECK(v[0] > 0.5f);
  const float tilt[] = { 0.0f, 2.0f, 4.0f };
  for (int i = 0; i < 3; i++) {
    const float s = blindOnFloor(true, tilt[i], 0.1f, 2.8f, v);
    CHECK(s > 0.0f && s < 2.6f);
    CHECK(v[0] < 0.10f);
    CHECK(v[1] < 0.50f);
  }

  printf("%d checks, %d failures\n", checks, failures);
  return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
