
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

    // Number of complete sensor samples
    uint32_t sample_count;

    // Distance when junction scan started
    double start_distance_mm;

    // Evidence collected from each sensor row
    uint32_t left_hits[SENSOR_ROW_COUNT];
    uint32_t right_hits[SENSOR_ROW_COUNT];
    uint32_t center_hits[SENSOR_ROW_COUNT];

} JunctionAnalyzer;


// ==========================================
// JUNCTION ANALYSIS RESULT
// ==========================================

typedef struct {

    bool complete;
    bool aborted;

    // Absolute map directions
    MazeExitState exits[4];

    // Direction evidence
    bool left_evidence;
    bool right_evidence;
    bool straight_evidence;

    uint32_t left_front_hits;
    uint32_t left_middle_hits;
    uint32_t right_front_hits;
    uint32_t right_middle_hits;
    uint32_t straight_front_hits;
    uint32_t straight_middle_hits;

    // Scan statistics
    uint32_t sample_count;

    double scan_distance_mm;

} JunctionAnalysis;


// ==========================================
// INITIALIZATION
// ==========================================

void junction_analyzer_init(
    JunctionAnalyzer *analyzer
);


// ==========================================
// START SCANNING
// ==========================================

bool junction_analyzer_begin(
    JunctionAnalyzer *analyzer,
    double currentDistance_mm
);


// ==========================================
// COLLECT SENSOR EVIDENCE
// ==========================================

bool junction_analyzer_update(
    JunctionAnalyzer *analyzer,
    const IntersectionObservation *observation,
    MazeDirection heading,
    double currentDistance_mm,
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
