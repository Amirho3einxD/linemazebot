
#include "line_estimator.h"

#include <string.h>
#include <stddef.h>


// ==========================================
// ESTIMATE ONE SENSOR ROW
// ==========================================

static LineEstimate estimate_one_row(
    const SensorFrame *frame,
    int row
) {

    LineEstimate result = {0};

    double weightedPosition = 0.0;
    double totalStrength = 0.0;

    int firstActive = -1;
    int lastActive = -1;

    bool previousActive = false;


    // --------------------------------------
    // Process seven sensors
    // --------------------------------------

    for (int i = 0; i < SENSOR_COUNT; i++) {

        if (!frame->valid[row][i]) {

            previousActive = false;
            continue;
        }

        double darkness = frame->darkness[row][i];


        // ----------------------------------
        // Detect line
        // ----------------------------------

        bool active =
            darkness >= SENSOR_LINE_THRESHOLD;


        if (!active) {

            previousActive = false;
            continue;
        }


        // ----------------------------------
        // Detect separate clusters
        // ----------------------------------

        if (!previousActive) {
            result.cluster_count++;
        }

        previousActive = true;


        // ----------------------------------
        // Sensor position in millimeters
        // ----------------------------------

        double position =
            (
                (double)i -
                ((double)SENSOR_COUNT - 1.0) / 2.0
            ) * SENSOR_SPACING_MM;


        // ----------------------------------
        // Weighted position
        // ----------------------------------

        double weight =
            darkness - SENSOR_LINE_THRESHOLD;


        weightedPosition += weight * position;

        totalStrength += weight;

        result.active_count++;


        if (firstActive < 0)
            firstActive = i;

        lastActive = i;
    }


    // ======================================
    // CHECK RESULT
    // ======================================

    if (
        result.active_count == 0 ||
        totalStrength <= 0.000001
    ) {

        return result;
    }


    // ======================================
    // FINAL POSITION
    // ======================================

    result.valid = true;

    result.position_mm =
        weightedPosition / totalStrength;

    result.strength = totalStrength;


    // ======================================
    // DETECT LINE SPAN
    // ======================================

    result.span_mm =
        (lastActive - firstActive) * SENSOR_SPACING_MM;


    // ======================================
    // DETECT AMBIGUOUS PATTERNS
    // ======================================

    result.ambiguous =
        result.cluster_count > 1;


    return result;
}


// ==========================================
// PROCESS ALL THREE SENSOR ROWS
// ==========================================

bool line_estimator_process(
    const SensorFrame *frame,
    LineEstimateSet *result
) {

    if (
        frame == NULL ||
        result == NULL
    ) {

        return false;
    }


    memset(result, 0, sizeof(*result));


    // --------------------------------------
    // Estimate front, middle and rear rows
    // --------------------------------------

    for (int row = 0; row < SENSOR_ROW_COUNT; row++) {

        result->rows[row] =
            estimate_one_row(frame, row);


        if (result->rows[row].valid) {
            result->any_valid = true;
        }
    }


    return result->any_valid;
}
