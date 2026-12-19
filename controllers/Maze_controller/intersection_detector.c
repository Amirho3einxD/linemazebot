#include "intersection_detector.h"

#include <string.h>
#include <stddef.h>


// ==========================================
// CHECK WHETHER A SENSOR ROW IS FORWARD
// ==========================================

static bool is_forward_row(int row) {

    return row == ROW_FRONT || row == ROW_MIDDLE;
}


// ==========================================
// PROCESS SENSOR PATTERN
// ==========================================

bool intersection_detector_process(
    const SensorFrame *frame,
    const LineEstimateSet *lineEstimates,
    IntersectionObservation *observation
) {

    if (frame == NULL || lineEstimates == NULL || observation == NULL)
        return false;

    memset(observation, 0, sizeof(*observation));

    bool forwardIntersectionCandidate = false;

    // Sensor masks for 7-sensor row:
    // RIGHT:  indices 0,1,2 (0x07), outermost 0 (0x01)
    // CENTER: index   3     (0x08), inner band 2,3,4 (0x1C)
    // LEFT:   indices 4,5,6 (0x70), outermost 6 (0x40)
    const uint8_t INNER_BAND_MASK  = 0x1C;
    const uint8_t LEFT_INNER_MASK  = 0x0C; // center (3) or inner-right (2)
    const uint8_t RIGHT_INNER_MASK = 0x18; // center (3) or inner-left (4)
    const uint8_t OUTER_RIGHT_PAIR = 0x03; // sensors 0 & 1 (contiguous outer right)
    const uint8_t OUTER_LEFT_PAIR  = 0x60; // sensors 5 & 6 (contiguous outer left)

    for (int row = 0; row < SENSOR_ROW_COUNT; row++) {

        bool forwardRow = is_forward_row(row);

        bool rowCenterActive = false;

        for (int i = 0; i < SENSOR_COUNT; i++) {

            if (!frame->valid[row][i])
                continue;

            observation->validCount[row]++;
            observation->totalValidSensors++;

            double darkness = frame->darkness[row][i];

            if (darkness < SENSOR_LINE_THRESHOLD)
                continue;

            observation->activeMask[row] |= (uint8_t)(1U << i);
            observation->activeCount[row]++;
            observation->totalActiveSensors++;

            if (i < INTERSECTION_SIDE_SENSOR_COUNT) {
                observation->rightCount[row]++;
            } else if (i == INTERSECTION_SIDE_SENSOR_COUNT) {
                observation->centerActive[row] = true;
                rowCenterActive = true;
            } else {
                observation->leftCount[row]++;
            }
        }

        if (!forwardRow)
            continue;

        uint8_t mask = observation->activeMask[row];
        bool innerBandActive = (mask & INNER_BAND_MASK) != 0;

        // Symmetric contiguous branch detection (immune to 3-sensor shifted lines on curves
        // AND immune to close parallel neighbor lines separated by a white gap at sensor 1/5!):
        // A true side branch extends contiguously out through both outer sensors (5&6 or 0&1),
        // lighting >= 4 sensors simultaneously.
        bool rowLeftBranch =
            (mask & LEFT_INNER_MASK) != 0 &&
            (mask & OUTER_LEFT_PAIR) == OUTER_LEFT_PAIR &&
            observation->leftCount[row] >= 2 &&
            observation->activeCount[row] >= 4;

        bool rowRightBranch =
            (mask & RIGHT_INNER_MASK) != 0 &&
            (mask & OUTER_RIGHT_PAIR) == OUTER_RIGHT_PAIR &&
            observation->rightCount[row] >= 2 &&
            observation->activeCount[row] >= 4;

        if (rowCenterActive || innerBandActive)
            observation->centerPath = true;

        if (rowLeftBranch)
            observation->leftActivity = true;

        if (rowRightBranch)
            observation->rightActivity = true;

        bool rowWide =
            observation->activeCount[row] >= INTERSECTION_WIDE_ACTIVE_MIN;

        if (rowWide)
            observation->widePattern = true;

        // Require symmetric outer-left AND outer-right activity for multi-cluster
        // intersection triggers (e.g., circular start/goal ring or Y-fork), so a
        // one-sided close parallel line grazing sensor 0 or 6 NEVER falsely triggers!
        bool rowMultipleClusters =
            lineEstimates->rows[row].valid &&
            lineEstimates->rows[row].cluster_count > 1 &&
            (mask & 0x60) != 0 &&
            (mask & 0x03) != 0;

        if (rowMultipleClusters)
            observation->multipleClusters = true;

        if (rowLeftBranch || rowRightBranch || rowWide || rowMultipleClusters)
            forwardIntersectionCandidate = true;
    }

    if (observation->totalValidSensors == 0) {
        observation->pattern = PATTERN_INVALID;
        return false;
    }

    observation->valid = true;

    // Require complete forward rows (FRONT + MIDDLE); do not fail just
    // because rear row is partial or diagnostic.
    bool forwardRowsComplete =
        observation->validCount[ROW_FRONT] == SENSOR_COUNT &&
        observation->validCount[ROW_MIDDLE] == SENSOR_COUNT;

    observation->lineLost =
        forwardRowsComplete &&
        observation->activeCount[ROW_FRONT] == 0 &&
        observation->activeCount[ROW_MIDDLE] == 0;

    observation->possibleIntersection = forwardIntersectionCandidate;

    if (!forwardRowsComplete) {
        observation->pattern = PATTERN_PARTIAL_DATA;
    } else if (observation->lineLost) {
        observation->pattern = PATTERN_NO_LINE;
    } else if (observation->possibleIntersection) {
        observation->pattern = PATTERN_POSSIBLE_BRANCH;
    } else if (
        (observation->activeCount[ROW_FRONT] +
         observation->activeCount[ROW_MIDDLE]) > 0 &&
        !observation->centerPath
    ) {
        observation->pattern = PATTERN_OFF_CENTER_LINE;
    } else {
        observation->pattern = PATTERN_NORMAL_LINE;
    }

    return true;
}
