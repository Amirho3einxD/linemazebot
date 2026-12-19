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
        count += (int)(mask & 1U);
        mask >>= 1;
    }

    return count;
}


// ==========================================
// CLAMP HELPER
// ==========================================

static double clamp_distance(double value, double lo, double hi) {

    if (value < lo)
        return lo;

    if (value > hi)
        return hi;

    return value;
}


// ==========================================
// INITIALIZE & RESET
// ==========================================

void junction_analyzer_init(
    JunctionAnalyzer *analyzer
) {

    if (analyzer == NULL)
        return;

    memset(analyzer, 0, sizeof(*analyzer));
    analyzer->min_row_hits = JUNCTION_MIN_ROW_HITS;
    analyzer->initialized = true;
}


void junction_analyzer_set_min_row_hits(
    JunctionAnalyzer *analyzer,
    uint32_t minHits
) {

    if (analyzer == NULL)
        return;

    analyzer->min_row_hits = (minHits >= 1) ? minHits : JUNCTION_MIN_ROW_HITS;
}


void junction_analyzer_reset(
    JunctionAnalyzer *analyzer
) {

    if (analyzer == NULL)
        return;

    uint32_t savedMin = (analyzer->min_row_hits >= 1)
        ? analyzer->min_row_hits
        : JUNCTION_MIN_ROW_HITS;
    memset(analyzer, 0, sizeof(*analyzer));
    analyzer->min_row_hits = savedMin;
    analyzer->initialized = true;
}


// ==========================================
// BEGIN JUNCTION SCAN
// ==========================================

bool junction_analyzer_begin(
    JunctionAnalyzer *analyzer,
    double currentDistance_mm,
    double currentHeading_rad
) {

    if (
        analyzer == NULL ||
        !isfinite(currentDistance_mm) ||
        !isfinite(currentHeading_rad)
    ) {
        return false;
    }

    junction_analyzer_reset(analyzer);

    analyzer->start_distance_mm = currentDistance_mm;
    analyzer->locked_heading_rad = currentHeading_rad;
    analyzer->target_advance_mm = JUNCTION_DEFAULT_CENTER_ADVANCE_MM;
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

    if (analyzer == NULL || observation == NULL || !observation->valid)
        return false;

    if (
        observation->validCount[ROW_FRONT] != SENSOR_COUNT ||
        observation->validCount[ROW_MIDDLE] != SENSOR_COUNT
    ) {
        return false;
    }

    analyzer->sample_count++;

    const uint8_t RIGHT_MASK       = 0x07;
    const uint8_t OUTER_RIGHT_BIT  = 0x01;
    const uint8_t INNER_BAND_MASK  = 0x1C;
    const uint8_t LEFT_INNER_MASK  = 0x0C;
    const uint8_t RIGHT_INNER_MASK = 0x18;
    const uint8_t LEFT_MASK        = 0x70;
    const uint8_t OUTER_LEFT_BIT   = 0x40;

    // --------------------------------------
    // 1. SYMMETRIC LATERAL BRANCH & BAR SPAN
    // --------------------------------------

    if (scanDistance <= JUNCTION_BRANCH_WINDOW_MM) {

        for (int row = ROW_FRONT; row <= ROW_MIDDLE; row++) {

            uint8_t mask = observation->activeMask[row];
            int leftCount = count_active_bits(mask & LEFT_MASK);
            int rightCount = count_active_bits(mask & RIGHT_MASK);
            int totalActive = observation->activeCount[row];

            bool leftMatch =
                ((mask & LEFT_INNER_MASK) != 0 &&
                 (mask & 0x60) == 0x60 &&
                 leftCount >= 2 &&
                 totalActive >= 4) ||
                (observation->multipleClusters &&
                 leftCount >= 2 &&
                 (mask & OUTER_LEFT_BIT) != 0);

            bool rightMatch =
                ((mask & RIGHT_INNER_MASK) != 0 &&
                 (mask & 0x03) == 0x03 &&
                 rightCount >= 2 &&
                 totalActive >= 4) ||
                (observation->multipleClusters &&
                 rightCount >= 2 &&
                 (mask & OUTER_RIGHT_BIT) != 0);

            if (leftMatch)
                analyzer->left_hits[row]++;

            if (rightMatch)
                analyzer->right_hits[row]++;

            // Restrict vertex midpoint tracking to <= 35 mm so diverging 45°/60° Y-arms
            // do not push the axle-centering target past the true intersection vertex
            if ((leftMatch || rightMatch) && scanDistance <= 35.0) {
                if (row == ROW_FRONT) {
                    if (!analyzer->front_branch_seen) {
                        analyzer->front_first_dist_mm = scanDistance;
                        analyzer->front_branch_seen = true;
                    }
                    analyzer->front_last_dist_mm = scanDistance;
                } else if (row == ROW_MIDDLE) {
                    if (!analyzer->middle_branch_seen) {
                        analyzer->middle_first_dist_mm = scanDistance;
                        analyzer->middle_branch_seen = true;
                    }
                    analyzer->middle_last_dist_mm = scanDistance;
                }
            }
        }

        // Near arc of a circular start/goal ring MUST light BOTH outermost pairs
        // (left 5/6 = 0x60 AND right 0/1 = 0x03) simultaneously during multi-cluster
        // entry, preventing one-sided acute 45°/135° V-corners from triggering ring=1!
        uint8_t combinedMask =
            observation->activeMask[ROW_FRONT] | observation->activeMask[ROW_MIDDLE];
        if (
            scanDistance <= 25.0 &&
            observation->multipleClusters &&
            (combinedMask & 0x60) != 0 &&
            (combinedMask & 0x03) != 0
        ) {
            analyzer->ring_near_arc_hits++;
            if (analyzer->ring_near_arc_hits >= 2) {
                analyzer->ring_near_arc_seen = true;
            }
        }
    }

    // Compute exact axle-centering distance once both rows crossed the bar
    if (!analyzer->center_target_computed && scanDistance > JUNCTION_BRANCH_WINDOW_MM) {

        double refined = JUNCTION_DEFAULT_CENTER_ADVANCE_MM;

        if (analyzer->front_branch_seen && analyzer->middle_branch_seen) {
            double fromFront =
                0.5 * (analyzer->front_first_dist_mm + analyzer->front_last_dist_mm) +
                SENSOR_FRONT_OFFSET_FROM_AXLE_MM;
            double fromMiddle =
                0.5 * (analyzer->middle_first_dist_mm + analyzer->middle_last_dist_mm) +
                SENSOR_MIDDLE_OFFSET_FROM_AXLE_MM;
            refined = 0.5 * (fromFront + fromMiddle);
        } else if (analyzer->front_branch_seen) {
            refined =
                0.5 * (analyzer->front_first_dist_mm + analyzer->front_last_dist_mm) +
                SENSOR_FRONT_OFFSET_FROM_AXLE_MM;
        } else if (analyzer->middle_branch_seen) {
            refined =
                0.5 * (analyzer->middle_first_dist_mm + analyzer->middle_last_dist_mm) +
                SENSOR_MIDDLE_OFFSET_FROM_AXLE_MM;
        }

        analyzer->target_advance_mm = clamp_distance(
            refined,
            JUNCTION_MIN_CENTER_ADVANCE_MM,
            JUNCTION_MAX_CENTER_ADVANCE_MM
        );
        analyzer->center_target_computed = true;
    }

    // --------------------------------------
    // 2. STRAIGHT CONTINUATION EVIDENCE
    // --------------------------------------

    if (
        scanDistance >= JUNCTION_STRAIGHT_CHECK_START_MM &&
        scanDistance <= JUNCTION_STRAIGHT_CHECK_END_MM
    ) {
        for (int row = ROW_FRONT; row <= ROW_MIDDLE; row++) {
            uint8_t mask = observation->activeMask[row];
            int activeCount = observation->activeCount[row];
            bool innerActive = (mask & INNER_BAND_MASK) != 0;

            if (innerActive && activeCount <= 4) {
                analyzer->center_hits[row]++;
            }
        }
    }

    // --------------------------------------
    // 3. SOLID GOAL PAD DETECTION
    // --------------------------------------

    bool bothVeryWide =
        observation->activeCount[ROW_FRONT] >= 6 &&
        observation->activeCount[ROW_MIDDLE] >= 6;

    if (bothVeryWide) {
        if (!analyzer->solid_pad_active) {
            analyzer->solid_pad_active = true;
            analyzer->solid_pad_start_mm = scanDistance;
        } else if (
            scanDistance - analyzer->solid_pad_start_mm >=
            JUNCTION_SOLID_GOAL_DISTANCE_MM
        ) {
            if (!analyzer->solid_pad_detected) {
                analyzer->solid_pad_detected = true;
                // Center axle dead-center inside solid goal pad so 180° return
                // puts all sensor rows completely outside the pad on the black line
                if (analyzer->target_advance_mm < JUNCTION_SOLID_PAD_CENTER_ADVANCE_MM) {
                    analyzer->target_advance_mm = JUNCTION_SOLID_PAD_CENTER_ADVANCE_MM;
                }
            }
        }
    } else {
        analyzer->solid_pad_active = false;
    }

    // --------------------------------------
    // 4. CIRCULAR RING MARKER DETECTION
    //    Near arc -> inner line -> white tip gap (-> optional far arc)
    // --------------------------------------

    if (analyzer->ring_near_arc_seen) {

        if (scanDistance >= 20.0 && scanDistance <= 52.0) {
            bool cleanInnerLine =
                (observation->activeMask[ROW_FRONT] & INNER_BAND_MASK) != 0 &&
                observation->activeCount[ROW_FRONT] <= 4 &&
                (observation->activeMask[ROW_MIDDLE] & INNER_BAND_MASK) != 0 &&
                observation->activeCount[ROW_MIDDLE] <= 4;

            if (cleanInnerLine)
                analyzer->ring_inner_line_hits++;
        }

        if (scanDistance >= 50.0 && analyzer->ring_inner_line_hits >= 8) {
            bool forwardWhite =
                observation->activeCount[ROW_FRONT] == 0 &&
                observation->activeCount[ROW_MIDDLE] == 0;

            if (!analyzer->ring_gap_confirmed) {
                if (forwardWhite) {
                    if (!analyzer->ring_gap_active) {
                        analyzer->ring_gap_active = true;
                        analyzer->ring_gap_start_mm = scanDistance;
                    } else if (
                        scanDistance - analyzer->ring_gap_start_mm >=
                        JUNCTION_GOAL_RING_GAP_MIN_MM
                    ) {
                        // Confirm ring ONLY when BOTH front and middle rows saw
                        // symmetric left & right near-arc hits (zero false positives
                        // on asymmetric Y-junctions or acute V-corners!)
                        if (analyzer->left_hits[ROW_FRONT] >= 4 &&
                            analyzer->left_hits[ROW_MIDDLE] >= 4 &&
                            analyzer->right_hits[ROW_FRONT] >= 4 &&
                            analyzer->right_hits[ROW_MIDDLE] >= 4) {
                            analyzer->ring_gap_confirmed = true;
                            analyzer->ring_marker_detected = true;
                            // Extend advance from near-arc midpoint into exact ring center
                            // so 180° return lands all sensors cleanly outside the ring on the line!
                            analyzer->target_advance_mm = clamp_distance(
                                analyzer->target_advance_mm + JUNCTION_RING_CENTER_EXTRA_MM,
                                JUNCTION_MIN_CENTER_ADVANCE_MM,
                                JUNCTION_MAX_RING_ADVANCE_MM
                            );
                        }
                    }
                } else {
                    analyzer->ring_gap_active = false;
                }
            } else if (
                observation->activeCount[ROW_FRONT] >= 2 ||
                observation->activeCount[ROW_MIDDLE] >= 2
            ) {
                analyzer->ring_far_arc_hits++;
            }
        }
    }

    return true;
}


// ==========================================
// SYMMETRIC BRANCH CONFIRMATION
// ==========================================

static bool has_branch_evidence(
    const uint32_t hits[SENSOR_ROW_COUNT],
    uint32_t minHits
) {

    uint32_t req = (minHits >= 1) ? minHits : JUNCTION_MIN_ROW_HITS;
    return
        (hits[ROW_FRONT] >= req && hits[ROW_MIDDLE] >= req) ||
        (hits[ROW_FRONT] >= 1 && hits[ROW_MIDDLE] >= req + 2);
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

    memset(result, 0, sizeof(*result));

    result->complete = true;
    result->sample_count = analyzer->sample_count;
    result->scan_distance_mm = scanDistance;
    result->target_advance_mm = analyzer->target_advance_mm;
    uint32_t reqHits = (analyzer->min_row_hits >= 1)
        ? analyzer->min_row_hits
        : JUNCTION_MIN_ROW_HITS;

    bool trueSolidGoalPad =
        analyzer->solid_pad_detected &&
        !has_branch_evidence(analyzer->center_hits, reqHits);

    result->goal_pad_detected = trueSolidGoalPad;
    result->ring_marker_detected = analyzer->ring_marker_detected;

    for (int d = 0; d < 4; d++) {
        result->exits[d] = EXIT_BLOCKED;
    }

    result->left_front_hits = analyzer->left_hits[ROW_FRONT];
    result->left_middle_hits = analyzer->left_hits[ROW_MIDDLE];
    result->right_front_hits = analyzer->right_hits[ROW_FRONT];
    result->right_middle_hits = analyzer->right_hits[ROW_MIDDLE];
    result->straight_front_hits = analyzer->center_hits[ROW_FRONT];
    result->straight_middle_hits = analyzer->center_hits[ROW_MIDDLE];

    if (trueSolidGoalPad || analyzer->ring_marker_detected) {
        result->left_evidence = false;
        result->right_evidence = false;
        result->straight_evidence = false;
    } else {
        result->left_evidence = has_branch_evidence(analyzer->left_hits, reqHits);
        result->right_evidence = has_branch_evidence(analyzer->right_hits, reqHits);
        result->straight_evidence = has_branch_evidence(analyzer->center_hits, reqHits);

        // If a confirmed branch candidate ended with L=0 R=0 S=0 (e.g. a 45°-55°
        // non-90° bend that turned away just before accumulating 3 hits per row),
        // promote the side that recorded hits instead of misclassifying as dead end!
        if (!result->left_evidence && !result->right_evidence && !result->straight_evidence) {
            uint32_t lt = analyzer->left_hits[ROW_FRONT] + analyzer->left_hits[ROW_MIDDLE];
            uint32_t rt = analyzer->right_hits[ROW_FRONT] + analyzer->right_hits[ROW_MIDDLE];
            if (lt > rt && lt >= 1) {
                result->left_evidence = true;
            } else if (rt > lt && rt >= 1) {
                result->right_evidence = true;
            }
        }
    }

    MazeDirection leftDirection =
        maze_mapper_relative_to_absolute(heading, RELATIVE_LEFT);
    MazeDirection rightDirection =
        maze_mapper_relative_to_absolute(heading, RELATIVE_RIGHT);
    MazeDirection straightDirection =
        maze_mapper_relative_to_absolute(heading, RELATIVE_STRAIGHT);
    MazeDirection backDirection =
        maze_mapper_relative_to_absolute(heading, RELATIVE_BACK);

    if (result->left_evidence)
        result->exits[leftDirection] = EXIT_OPEN;

    if (result->right_evidence)
        result->exits[rightDirection] = EXIT_OPEN;

    if (result->straight_evidence)
        result->exits[straightDirection] = EXIT_OPEN;

    if (hasPreviousNode)
        result->exits[backDirection] = EXIT_OPEN;
}


// ==========================================
// UPDATE JUNCTION ANALYSIS
// ==========================================

bool junction_analyzer_update(
    JunctionAnalyzer *analyzer,
    const IntersectionObservation *observation,
    MazeDirection heading,
    double currentDistance_mm,
    double dt_seconds,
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
        !isfinite(currentDistance_mm) ||
        !isfinite(dt_seconds) ||
        dt_seconds <= 0.0
    ) {
        return false;
    }

    memset(result, 0, sizeof(*result));

    double scanDistance = currentDistance_mm - analyzer->start_distance_mm;
    if (scanDistance < 0.0)
        return false;

    analyzer->elapsed_ms += dt_seconds * 1000.0;

    if (analyzer->elapsed_ms >= JUNCTION_SCAN_MAX_DURATION_MS) {
        result->complete = true;
        result->aborted = true;
        result->sample_count = analyzer->sample_count;
        result->scan_distance_mm = scanDistance;
        analyzer->collecting = false;
        return true;
    }

    collect_sensor_evidence(analyzer, observation, scanDistance);

    if (scanDistance < analyzer->target_advance_mm) {
        return true;
    }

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
