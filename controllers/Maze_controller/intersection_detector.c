
#include "intersection_detector.h"

#include <string.h>
#include <stddef.h>


// ==========================================
// CHECK WHETHER A SENSOR ROW IS FORWARD
// ==========================================

static bool is_forward_row(int row) {

    return
        row == ROW_FRONT ||
        row == ROW_MIDDLE;
}


// ==========================================
// PROCESS SENSOR PATTERN
// ==========================================

bool intersection_detector_process(
    const SensorFrame *frame,
    const LineEstimateSet *lineEstimates,
    IntersectionObservation *observation
) {

    if (
        frame == NULL ||
        lineEstimates == NULL ||
        observation == NULL
    ) {
        return false;
    }

    memset(
        observation,
        0,
        sizeof(*observation)
    );


    bool forwardIntersectionCandidate = false;


    // ======================================
    // READ ALL THREE SENSOR ROWS
    // ======================================

    for (int row = 0; row < SENSOR_ROW_COUNT; row++) {

        bool forwardRow = is_forward_row(row);

        bool rowCenterActive = false;
        bool rowLeftBranch = false;
        bool rowRightBranch = false;


        for (int i = 0; i < SENSOR_COUNT; i++) {

            if (!frame->valid[row][i]) {
                continue;
            }

            observation->validCount[row]++;
            observation->totalValidSensors++;


            double darkness =
                frame->darkness[row][i];


            if (darkness < SENSOR_LINE_THRESHOLD) {
                continue;
            }


            observation->activeMask[row] |=
                (uint8_t)(1U << i);

            observation->activeCount[row]++;
            observation->totalActiveSensors++;


            // ----------------------------------
            // RIGHT SIDE
            // Indexes 0, 1, 2
            // ----------------------------------

            if (i < 3) {

                observation->rightCount[row]++;

                // Only the two outer sensors
                // count as right branch evidence.

                if (i <= 1) {
                    rowRightBranch = true;
                }
            }


            // ----------------------------------
            // CENTER
            // Index 3
            // ----------------------------------

            else if (i == 3) {

                observation->centerActive[row] = true;

                rowCenterActive = true;
            }


            // ----------------------------------
            // LEFT SIDE
            // Indexes 4, 5, 6
            // ----------------------------------

            else {

                observation->leftCount[row]++;

                // Only the two outer sensors
                // count as left branch evidence.

                if (i >= 5) {
                    rowLeftBranch = true;
                }
            }
        }


        // ==================================
        // FORWARD ROW ANALYSIS
        // ==================================

        if (!forwardRow) {
            continue;
        }


        if (rowCenterActive) {
            observation->centerPath = true;
        }

        if (rowLeftBranch) {
            observation->leftActivity = true;
        }

        if (rowRightBranch) {
            observation->rightActivity = true;
        }


        // ----------------------------------
        // WIDE PATTERN
        // Only FRONT and MIDDLE are relevant
        // for detecting an upcoming junction.
        // ----------------------------------

        bool rowWide =
            observation->activeCount[row] >=
            INTERSECTION_WIDE_ACTIVE_MIN;

        if (rowWide) {
            observation->widePattern = true;
        }


        // ----------------------------------
        // MULTIPLE LINE CLUSTERS
        // ----------------------------------

        bool rowMultipleClusters =
            lineEstimates->rows[row].valid &&
            lineEstimates->rows[row].cluster_count > 1;

        if (rowMultipleClusters) {
            observation->multipleClusters = true;
        }


        // ----------------------------------
        // ROW-LOCAL BRANCH DECISION
        // ----------------------------------

        if (
            (
                rowCenterActive &&
                (
                    rowLeftBranch ||
                    rowRightBranch
                )
            )
            ||
            rowWide
            ||
            rowMultipleClusters
        ) {

            forwardIntersectionCandidate = true;
        }
    }


    // ======================================
    // SENSOR DATA VALIDATION
    // ======================================

    if (observation->totalValidSensors == 0) {

        observation->pattern = PATTERN_INVALID;

        return false;
    }

    observation->valid = true;


    bool completeSensorFrame =
        observation->totalValidSensors ==
        SENSOR_ROW_COUNT * SENSOR_COUNT;


    // ======================================
    // LINE LOST
    // ======================================

    // Rear sensors must not prevent forward
    // line-loss detection.

    observation->lineLost =
        completeSensorFrame &&
        observation->activeCount[ROW_FRONT] == 0 &&
        observation->activeCount[ROW_MIDDLE] == 0;


    // ======================================
    // POSSIBLE INTERSECTION
    // ======================================

    observation->possibleIntersection =
        forwardIntersectionCandidate;


    // ======================================
    // CLASSIFY CURRENT PATTERN
    // ======================================

    if (!completeSensorFrame) {

        observation->pattern =
            PATTERN_PARTIAL_DATA;
    }

    else if (observation->lineLost) {

        observation->pattern =
            PATTERN_NO_LINE;
    }

    else if (observation->possibleIntersection) {

        observation->pattern =
            PATTERN_POSSIBLE_BRANCH;
    }

    else if (
        (
            observation->activeCount[ROW_FRONT] +
            observation->activeCount[ROW_MIDDLE]
        ) > 0 &&
        !observation->centerPath
    ) {

        observation->pattern =
            PATTERN_OFF_CENTER_LINE;
    }

    else {

        observation->pattern =
            PATTERN_NORMAL_LINE;
    }


    return true;
}
