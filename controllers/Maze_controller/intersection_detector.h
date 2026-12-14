
#ifndef INTERSECTION_DETECTOR_H
#define INTERSECTION_DETECTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "line_estimator.h"


// ==========================================
// SENSOR PATTERN CLASSIFICATION
// ==========================================

typedef enum {

    PATTERN_INVALID,

    PATTERN_PARTIAL_DATA,

    PATTERN_NO_LINE,

    PATTERN_NORMAL_LINE,

    PATTERN_OFF_CENTER_LINE,

    PATTERN_POSSIBLE_BRANCH

} SensorPatternType;


// ==========================================
// INTERSECTION OBSERVATION
// ==========================================

typedef struct {

    bool valid;

    // 7-bit active sensor mask for each row
    uint8_t activeMask[SENSOR_ROW_COUNT];

    // Valid sensor count for each row
    int validCount[SENSOR_ROW_COUNT];

    // Active sensor count for each row
    int activeCount[SENSOR_ROW_COUNT];

    // Lateral sensor activity
    int leftCount[SENSOR_ROW_COUNT];
    int rightCount[SENSOR_ROW_COUNT];

    // Center sensor status
    bool centerActive[SENSOR_ROW_COUNT];

    // Aggregated observations
    bool leftActivity;
    bool rightActivity;
    bool centerPath;

    // Detection information
    bool multipleClusters;
    bool widePattern;
    bool possibleIntersection;
    bool lineLost;

    int totalValidSensors;
    int totalActiveSensors;

    SensorPatternType pattern;

} IntersectionObservation;


// ==========================================
// PUBLIC FUNCTION
// ==========================================

bool intersection_detector_process(
    const SensorFrame *frame,
    const LineEstimateSet *lineEstimates,
    IntersectionObservation *observation
);


#endif
