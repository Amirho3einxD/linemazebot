#include "intersection_tracker.h"
#include "config.h"

#include <string.h>
#include <limits.h>


// ==========================================
// INITIALIZE TRACKER
// ==========================================

void intersection_tracker_init(
    IntersectionTracker *tracker
) {

    if (tracker == NULL)
        return;

    int savedConfirm = (tracker->branchConfirmFrames >= 1)
        ? tracker->branchConfirmFrames
        : BRANCH_CONFIRM_FRAMES;
    memset(tracker, 0, sizeof(*tracker));
    tracker->branchConfirmFrames = savedConfirm;
}


void intersection_tracker_set_branch_confirm_frames(
    IntersectionTracker *tracker,
    int confirmFrames
) {

    if (tracker == NULL)
        return;

    tracker->branchConfirmFrames =
        (confirmFrames >= 1) ? confirmFrames : BRANCH_CONFIRM_FRAMES;
}


// ==========================================
// UPDATE TRACKER
// ==========================================

bool intersection_tracker_update(
    IntersectionTracker *tracker,
    const IntersectionObservation *observation,
    TrackedIntersectionEvent *event
) {

    if (tracker == NULL || observation == NULL || event == NULL)
        return false;

    memset(event, 0, sizeof(*event));
    event->type = EVENT_NONE;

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
        event->confirmationFrames = tracker->lostFrames;

        if (tracker->lostFrames >= LINE_LOST_CONFIRM_FRAMES) {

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
        event->confirmationFrames = tracker->branchFrames;

        int reqFrames = (tracker->branchConfirmFrames >= 1)
            ? tracker->branchConfirmFrames
            : BRANCH_CONFIRM_FRAMES;
        if (tracker->branchFrames >= reqFrames) {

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
    event->confirmationFrames = tracker->normalFrames;

    if (tracker->normalFrames >= EVENT_RESET_FRAMES) {
        tracker->branchLatched = false;
        tracker->lostLatched = false;
    }

    return true;
}
