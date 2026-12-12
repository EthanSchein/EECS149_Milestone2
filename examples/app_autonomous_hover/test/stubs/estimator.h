#pragma once
typedef enum { StateEstimatorTypeAutoSelect = 0, StateEstimatorTypeComplementary, StateEstimatorTypeKalman } StateEstimatorType;
StateEstimatorType stateEstimatorGetType(void);

/* As in stabilizer_types.h (the fields the app uses) */
typedef struct { float dpixelx, dpixely, stdDevX, stdDevY, dt; } flowMeasurement_t;
void estimatorEnqueueFlow(const flowMeasurement_t* flow);
