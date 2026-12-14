
#include "junction_analyzer.h"
#include "config.h"

#include <string.h>
#include <math.h>
#include <stddef.h>


// ==========================================
// COUNT ACTIVE BITS
// ==========================================

static int count_active_bits(uint8_t mask) {

    int count = 0;

    while (mask != 0) {

        count += mask & 1U;

        mask >>= 1;
    }

    return count;
}


// ==========================================
// INITIALIZE ANALYZER
// ==========================================

void junction_analyzer_init(
    JunctionAnalyzer *analyzer
) {

    if (analyzer == NULL)
        return;

    memset(
        analyzer,
        0,
        sizeof(*analyzer)
    );

    analyzer->initialized = true;
}


// ==========================================
// RESET ANALYZER
// ==========================================

void junction_analyzer_reset(
    JunctionAnalyzer *analyzer
) {

    if (analyzer == NULL)
        return;

    memset(
        analyzer,
        0,
        sizeof(*analyzer)
    );

    analyzer->initialized = true;
}


// ==========================================
// BEGIN JUNCTION SCAN
// ==========================================

bool junction_analyzer_begin(
    JunctionAnalyzer *analyzer,
    double currentDistance_mm
) {

    if (
        analyzer == NULL ||
        !isfinite(currentDistance_mm)
    ) {
        return false;
    }

    junction_analyzer_reset(analyzer);

    analyzer->start_distance_mm =
        currentDistance_mm;

    analyzer->collecting = true;

    return true;
}


// ==========================================
// COLLECT SENSOR EVIDENCE
// ==========================================

static bool collect_sensor_evidence(
    JunctionAnalyzer *analyzer,
    const IntersectionObservation *observation,
    double scanDistance
) {

    if (
        analyzer == NULL ||
        observation == NULL ||
        !observation->valid
    ) {
        return false;
    }


    // All 21 sensors must be valid.
    // Incomplete frames are not used.

    for (int row = 0; row < SENSOR_ROW_COUNT; row++) {

        if (
            observation->validCount[row] !=
            SENSOR_COUNT
        ) {
            return false;
        }
    }


    analyzer->sample_count++;


    // ======================================
    // SENSOR MASKS
    // ======================================

    // Indexes 0,1,2 = RIGHT
    const uint8_t RIGHT_MASK = 0x07;

    // Index 3 = CENTER
    const uint8_t CENTER_MASK = 0x08;

    // Indexes 4,5,6 = LEFT
    const uint8_t LEFT_MASK = 0x70;


    // ======================================
    // ANALYZE EACH ROW
    // ======================================

    for (int row = 0; row < SENSOR_ROW_COUNT; row++) {

        uint8_t mask =
            observation->activeMask[row];


        int leftCount =
            count_active_bits(
                mask & LEFT_MASK
            );


        int rightCount =
            count_active_bits(
                mask & RIGHT_MASK
            );


        bool centerActive =
            (mask & CENTER_MASK) != 0;


        // ----------------------------------
        // LEFT BRANCH EVIDENCE
        // ----------------------------------

        if (
            centerActive &&
            leftCount >= 2
        ) {

            analyzer->left_hits[row]++;
        }


        // ----------------------------------
        // RIGHT BRANCH EVIDENCE
        // ----------------------------------

        if (
            rightCount >= 2 &&
            (centerActive || row == ROW_FRONT)
        ) {

            analyzer->right_hits[row]++;
        }


        // ----------------------------------
        // CENTER PATH EVIDENCE
        // ----------------------------------

        if (centerActive &&
            scanDistance >= JUNCTION_STRAIGHT_EVIDENCE_DELAY_MM) {

            analyzer->center_hits[row]++;
        }
    }


    return true;
}


// ==========================================
// CHECK WHETHER A BRANCH IS CONFIRMED
// ==========================================

static bool has_branch_evidence(
    const uint32_t hits[SENSOR_ROW_COUNT]
) {

    return
        hits[ROW_FRONT] >= JUNCTION_MIN_ROW_HITS &&
        hits[ROW_MIDDLE] >= JUNCTION_MIN_ROW_HITS;
}


// ==========================================
// FINISH JUNCTION ANALYSIS
// ==========================================

static void finalize_analysis(
    JunctionAnalyzer *analyzer,
    MazeDirection heading,
    bool hasPreviousNode,
    double scanDistance,
    JunctionAnalysis *result
) {

    memset(
        result,
        0,
        sizeof(*result)
    );


    result->complete = true;

    result->sample_count =
        analyzer->sample_count;

    result->scan_distance_mm =
        scanDistance;


    // ======================================
    // INITIALIZE ALL DIRECTIONS AS UNKNOWN
    // ======================================

    for (int d = 0; d < 4; d++) {

        result->exits[d] = EXIT_UNKNOWN;
    }


    // ======================================
    // DETERMINE RELATIVE EXIT EVIDENCE
    // ======================================

    result->left_evidence =
        has_branch_evidence(
            analyzer->left_hits
        );


    /* A right branch can pass under the front row before the middle row
       reaches its lateral opening.  This is the observed geometry at the
       second junction: the front row sees 0x07, while the middle row sees
       the center boundary (0x08) but not two right sensors.  Require a
       strong, repeated front-right cluster; do not use the rear row. */
    result->right_evidence =
        analyzer->right_hits[ROW_FRONT] >= JUNCTION_MIN_ROW_HITS;


    result->straight_evidence =
        analyzer->center_hits[ROW_FRONT] >=
            JUNCTION_MIN_ROW_HITS &&
        analyzer->center_hits[ROW_MIDDLE] >=
            JUNCTION_MIN_ROW_HITS;

    result->left_front_hits = analyzer->left_hits[ROW_FRONT];
    result->left_middle_hits = analyzer->left_hits[ROW_MIDDLE];
    result->right_front_hits = analyzer->right_hits[ROW_FRONT];
    result->right_middle_hits = analyzer->right_hits[ROW_MIDDLE];
    result->straight_front_hits = analyzer->center_hits[ROW_FRONT];
    result->straight_middle_hits = analyzer->center_hits[ROW_MIDDLE];


    // ======================================
    // CONVERT TO ABSOLUTE DIRECTIONS
    // ======================================

    MazeDirection leftDirection =
        maze_mapper_relative_to_absolute(
            heading,
            RELATIVE_LEFT
        );


    MazeDirection rightDirection =
        maze_mapper_relative_to_absolute(
            heading,
            RELATIVE_RIGHT
        );


    MazeDirection straightDirection =
        maze_mapper_relative_to_absolute(
            heading,
            RELATIVE_STRAIGHT
        );


    MazeDirection backDirection =
        maze_mapper_relative_to_absolute(
            heading,
            RELATIVE_BACK
        );


    // ======================================
// REGISTER CONFIRMED OPEN EXITS
// ======================================

if (result->left_evidence) {
    result->exits[leftDirection] = EXIT_OPEN;
}

if (result->right_evidence) {
    result->exits[rightDirection] = EXIT_OPEN;
}

if (result->straight_evidence) {
    result->exits[straightDirection] = EXIT_OPEN;
}

if (hasPreviousNode) {
    result->exits[backDirection] = EXIT_OPEN;
}

// Unconfirmed directions remain EXIT_UNKNOWN.
}


// ==========================================
// UPDATE JUNCTION ANALYSIS
// ==========================================

bool junction_analyzer_update(
    JunctionAnalyzer *analyzer,
    const IntersectionObservation *observation,
    MazeDirection heading,
    double currentDistance_mm,
    bool hasPreviousNode,
    JunctionAnalysis *result
) {

    if (
        analyzer == NULL ||
        observation == NULL ||
        result == NULL ||
        !analyzer->initialized ||
        !analyzer->collecting ||
        heading > DIRECTION_WEST ||
        !isfinite(currentDistance_mm)
    ) {

        return false;
    }


    double scanDistance =
        currentDistance_mm -
        analyzer->start_distance_mm;


    if (scanDistance < 0.0) {

        return false;
    }


    // ======================================
    // MAXIMUM SCAN FRAME LIMIT
    // ======================================

    if (
        analyzer->sample_count >=
        JUNCTION_SCAN_MAX_FRAMES
    ) {

        memset(
            result,
            0,
            sizeof(*result)
        );

        result->complete = true;

        result->aborted = true;

        result->sample_count =
            analyzer->sample_count;

        analyzer->collecting = false;

        return true;
    }


    // ======================================
    // COLLECT CURRENT SENSOR FRAME
    // ======================================

    collect_sensor_evidence(analyzer, observation, scanDistance);


    // ======================================
    // CHECK SCAN DISTANCE
    // ======================================

    if (
        scanDistance <
        JUNCTION_SCAN_DISTANCE_MM
    ) {

        return true;
    }


    // ======================================
    // FINALIZE
    // ======================================

    finalize_analysis(
        analyzer,
        heading,
        hasPreviousNode,
        scanDistance,
        result
    );


    analyzer->collecting = false;


    return true;
}
