#include "line_estimator.h"

#include <math.h>
#include <string.h>
#include <stddef.h>


// ==========================================
// ESTIMATE ONE SENSOR ROW
// (Supports 5-25mm lines AND close parallel neighbor lines!)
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

    // Per-cluster tracking so a close parallel line grazing sensor 0 or 6
    // never blinds our tracking of the central line!
    double clPos[SENSOR_COUNT];
    double clStrength[SENSOR_COUNT];
    int clCount[SENSOR_COUNT];
    int clNum = 0;

    for (int i = 0; i < SENSOR_COUNT; i++) {

        if (!frame->valid[row][i]) {
            previousActive = false;
            continue;
        }

        double darkness = frame->darkness[row][i];
        bool active = darkness >= SENSOR_LINE_THRESHOLD;

        if (!active) {
            previousActive = false;
            continue;
        }

        if (!previousActive) {
            result.cluster_count++;
            if (clNum < SENSOR_COUNT) {
                clPos[clNum] = 0.0;
                clStrength[clNum] = 0.0;
                clCount[clNum] = 0;
                clNum++;
            }
        }

        previousActive = true;

        double position =
            ((double)i - ((double)SENSOR_COUNT - 1.0) / 2.0) *
            SENSOR_SPACING_MM;

        double weight = darkness - SENSOR_LINE_THRESHOLD;
        if (weight < 0.001)
            weight = 0.001;

        weightedPosition += weight * position;
        totalStrength += weight;
        result.active_count++;

        if (clNum > 0) {
            clPos[clNum - 1] += weight * position;
            clStrength[clNum - 1] += weight;
            clCount[clNum - 1]++;
        }

        if (firstActive < 0)
            firstActive = i;

        lastActive = i;
    }

    if (result.active_count == 0 || totalStrength <= 0.000001) {
        LineEstimate empty = {0};
        return empty;
    }

    result.valid = true;
    result.position_mm = weightedPosition / totalStrength;
    result.strength = totalStrength;
    result.span_mm = (double)(lastActive - firstActive) * SENSOR_SPACING_MM;
    result.ambiguous = result.cluster_count > 1;

    // Close parallel line disambiguation:
    // If multiple clusters exist, check if ONE clearly central cluster (|pos| <= 14 mm)
    // is accompanied only by detached outer neighbor cluster(s) (|pos| >= 22 mm).
    if (result.cluster_count > 1 && clNum >= 2) {
        int centralIdx = -1;
        int centralMatches = 0;
        for (int c = 0; c < clNum; c++) {
            double cpos = clPos[c] / clStrength[c];
            if (fabs(cpos) <= 14.0 && clCount[c] <= 4) {
                centralIdx = c;
                centralMatches++;
            }
        }
        if (centralMatches == 1 && centralIdx >= 0) {
            bool allOthersOuter = true;
            for (int c = 0; c < clNum; c++) {
                if (c == centralIdx)
                    continue;
                double opos = clPos[c] / clStrength[c];
                if (fabs(opos) < 22.0) {
                    allOthersOuter = false;
                    break;
                }
            }
            if (allOthersOuter) {
                result.position_mm = clPos[centralIdx] / clStrength[centralIdx];
                result.strength = clStrength[centralIdx];
                result.ambiguous = false;
            }
        }
    }

    return result;
}


// ==========================================
// PROCESS ALL THREE SENSOR ROWS
// ==========================================

bool line_estimator_process(
    const SensorFrame *frame,
    LineEstimateSet *result
) {

    if (frame == NULL || result == NULL)
        return false;

    memset(result, 0, sizeof(*result));

    for (int row = 0; row < SENSOR_ROW_COUNT; row++) {

        result->rows[row] = estimate_one_row(frame, row);

        if (result->rows[row].valid) {
            result->any_valid = true;
        }
    }

    return result->any_valid;
}
