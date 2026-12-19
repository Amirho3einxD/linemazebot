#ifndef JUNCTION_ANALYZER_H
#define JUNCTION_ANALYZER_H

#include <stdbool.h>
#include <stdint.h>

#include "intersection_detector.h"
#include "maze_mapper.h"


// ==========================================
// JUNCTION SCAN STATE
// ==========================================

typedef struct {

    bool initialized;
    bool collecting;

    // Number of valid forward sensor samples
    uint32_t sample_count;

    // Total elapsed scan time (milliseconds)
    double elapsed_ms;

    // Distance and locked heading when junction scan started
    double start_distance_mm;
    double locked_heading_rad;

    // Exact advance distance so drive wheel axle lands dead-center on junction
    double target_advance_mm;
    bool center_target_computed;

    // Cross-bar longitudinal span for sub-millimeter axle centering
    bool front_branch_seen;
    double front_first_dist_mm;
    double front_last_dist_mm;

    bool middle_branch_seen;
    double middle_first_dist_mm;
    double middle_last_dist_mm;

    // Evidence collected from each sensor row
    uint32_t left_hits[SENSOR_ROW_COUNT];
    uint32_t right_hits[SENSOR_ROW_COUNT];
    uint32_t center_hits[SENSOR_ROW_COUNT];

    // Solid black goal pad tracking (for competition finish boxes)
    bool solid_pad_active;
    double solid_pad_start_mm;
    bool solid_pad_detected;

    // Circular ring marker tracking (near arc -> inner line -> gap -> far arc)
    uint32_t ring_near_arc_hits;
    bool ring_near_arc_seen;
    uint32_t ring_inner_line_hits;
    bool ring_gap_active;
    double ring_gap_start_mm;
    bool ring_gap_confirmed;
    uint32_t ring_far_arc_hits;
    bool ring_marker_detected;

    // Adaptive hit threshold (3 standard, 2 on razor-thin 5-10mm lines)
    uint32_t min_row_hits;

} JunctionAnalyzer;


// ==========================================
// JUNCTION ANALYSIS RESULT
// ==========================================

typedef struct {

    bool complete;
    bool aborted;

    // Absolute map directions (EXIT_OPEN or EXIT_BLOCKED)
    MazeExitState exits[4];

    // Direction evidence
    bool left_evidence;
    bool right_evidence;
    bool straight_evidence;

    // Special floor markers
    bool goal_pad_detected;
    bool ring_marker_detected;

    uint32_t left_front_hits;
    uint32_t left_middle_hits;
    uint32_t right_front_hits;
    uint32_t right_middle_hits;
    uint32_t straight_front_hits;
    uint32_t straight_middle_hits;

    // Scan statistics
    uint32_t sample_count;
    double scan_distance_mm;
    double target_advance_mm;

} JunctionAnalysis;


// ==========================================
// INITIALIZATION
// ==========================================

void junction_analyzer_init(
    JunctionAnalyzer *analyzer
);

void junction_analyzer_set_min_row_hits(
    JunctionAnalyzer *analyzer,
    uint32_t minHits
);


// ==========================================
// START SCANNING
// ==========================================

bool junction_analyzer_begin(
    JunctionAnalyzer *analyzer,
    double currentDistance_mm,
    double currentHeading_rad
);


// ==========================================
// COLLECT SENSOR EVIDENCE
// ==========================================

bool junction_analyzer_update(
    JunctionAnalyzer *analyzer,
    const IntersectionObservation *observation,
    MazeDirection heading,
    double currentDistance_mm,
    double dt_seconds,
    bool hasPreviousNode,
    JunctionAnalysis *result
);


// ==========================================
// RESET
// ==========================================

void junction_analyzer_reset(
    JunctionAnalyzer *analyzer
);


#endif
