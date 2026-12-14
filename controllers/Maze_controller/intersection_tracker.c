
#include "intersection_tracker.h"

#include <string.h>
#include <limits.h>


// ==========================================
// CONFIRMATION PARAMETERS
// ==========================================

// Consecutive frames required to confirm a branch
#define BRANCH_CONFIRM_FRAMES 5

// Consecutive frames required to confirm line loss
#define LINE_LOST_CONFIRM_FRAMES 10

// Normal frames required to clear previous event
#define EVENT_RESET_FRAMES 8


// ==========================================
// INITIALIZE TRACKER
// ==========================================

void intersection_tracker_init(
    IntersectionTracker *tracker
) {

    if (tracker == NULL)
        return;

    memset(tracker, 0, sizeof(*tracker));
}


// ==========================================
// UPDATE TRACKER
// ==========================================

bool intersection_tracker_update(
    IntersectionTracker *tracker,
    const IntersectionObservation *observation,
    TrackedIntersectionEvent *event
) {

    if (
        tracker == NULL ||
        observation == NULL ||
        event == NULL
    ) {
        return false;
    }


    memset(event, 0, sizeof(*event));

    event->type = EVENT_NONE;


    // ======================================
    // INVALID OR INCOMPLETE DATA
    // ======================================

    if (
        !observation->valid ||
        observation->pattern == PATTERN_INVALID ||
        observation->pattern == PATTERN_PARTIAL_DATA
    ) {

        event->type = EVENT_DATA_UNAVAILABLE;

        return false;
    }


    // ======================================
    // LINE LOST
    // ======================================

    if (observation->lineLost) {

        tracker->branchFrames = 0;
        tracker->normalFrames = 0;

        if (tracker->lostFrames < INT_MAX)
            tracker->lostFrames++;

        event->type = EVENT_LINE_LOST;

        event->confirmationFrames =
            tracker->lostFrames;

        if (
            tracker->lostFrames >=
            LINE_LOST_CONFIRM_FRAMES
        ) {

            event->stable = true;

            if (!tracker->lostLatched) {

                event->newlyDetected = true;

                tracker->lostLatched = true;

                tracker->totalLostEvents++;
            }
        }

        return true;
    }


    // ======================================
    // POSSIBLE BRANCH
    // ======================================

    if (observation->possibleIntersection) {

        tracker->lostFrames = 0;
        tracker->normalFrames = 0;

        if (tracker->branchFrames < INT_MAX)
            tracker->branchFrames++;

        event->type = EVENT_BRANCH_CANDIDATE;

        event->confirmationFrames =
            tracker->branchFrames;

        if (
            tracker->branchFrames >=
            BRANCH_CONFIRM_FRAMES
        ) {

            event->stable = true;

            if (!tracker->branchLatched) {

                event->newlyDetected = true;

                tracker->branchLatched = true;

                tracker->totalBranchEvents++;
            }
        }

        return true;
    }


    // ======================================
    // NORMAL LINE
    // ======================================

    tracker->branchFrames = 0;
    tracker->lostFrames = 0;

    if (tracker->normalFrames < INT_MAX)
        tracker->normalFrames++;

    event->type = EVENT_NORMAL_LINE;

    event->stable = true;

    event->confirmationFrames =
        tracker->normalFrames;


    // ======================================
    // RESET EVENT LATCHES
    // ======================================

    if (
        tracker->normalFrames >=
        EVENT_RESET_FRAMES
    ) {

        tracker->branchLatched = false;
        tracker->lostLatched = false;
    }


    return true;
}
