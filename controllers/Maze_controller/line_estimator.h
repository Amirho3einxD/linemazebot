
#ifndef LINE_ESTIMATOR_H
#define LINE_ESTIMATOR_H

#include <stdbool.h>
#include "sensors.h"


// ==========================================
// SINGLE ROW LINE ESTIMATE
// ==========================================

typedef struct {

    bool valid;

    // Estimated line position in millimeters
    // Negative = right
    // Positive = left

    double position_mm;

    // Total detection strength
    double strength;

    // Number of active sensors
    int active_count;

    // Number of separate detected clusters
    int cluster_count;

    // Width of detected sensor region
    double span_mm;

    // Multiple separate clusters detected
    bool ambiguous;

} LineEstimate;


// ==========================================
// ALL THREE ROWS
// ==========================================

typedef struct {

    LineEstimate rows[SENSOR_ROW_COUNT];

    bool any_valid;

} LineEstimateSet;


// ==========================================
// PUBLIC FUNCTION
// ==========================================

bool line_estimator_process(
    const SensorFrame *frame,
    LineEstimateSet *result
);


#endif
