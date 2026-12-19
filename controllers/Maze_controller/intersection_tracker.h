
#ifndef INTERSECTION_TRACKER_H
#define INTERSECTION_TRACKER_H

#include <stdbool.h>
#include <stdint.h>

#include "intersection_detector.h"


// ==========================================
// TRACKED EVENTS
// ==========================================

typedef enum {

    EVENT_NONE,

    EVENT_NORMAL_LINE,

    EVENT_BRANCH_CANDIDATE,

    EVENT_LINE_LOST,

    EVENT_DATA_UNAVAILABLE

} IntersectionEventType;


// ==========================================
// TRACKER STATE
// ==========================================

typedef struct {

    int branchFrames;
    int lostFrames;
    int normalFrames;

    bool branchLatched;
    bool lostLatched;

    uint32_t totalBranchEvents;
    uint32_t totalLostEvents;

    // Adaptive confirmation threshold (5 normal/curves, 2 on razor-thin 5-10mm lines)
    int branchConfirmFrames;

} IntersectionTracker;


// ==========================================
// EVENT OUTPUT
// ==========================================

typedef struct {

    IntersectionEventType type;

    // True only when a new event is confirmed
    bool newlyDetected;

    // True when the condition is confirmed
    bool stable;

    int confirmationFrames;

} TrackedIntersectionEvent;


// ==========================================
// PUBLIC FUNCTIONS
// ==========================================

void intersection_tracker_init(
    IntersectionTracker *tracker
);

void intersection_tracker_set_branch_confirm_frames(
    IntersectionTracker *tracker,
    int confirmFrames
);

bool intersection_tracker_update(
    IntersectionTracker *tracker,
    const IntersectionObservation *observation,
    TrackedIntersectionEvent *event
);


#endif
