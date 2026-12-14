
#include "route_memory.h"
#include "config.h"

#include <math.h>
#include <string.h>
#include <stddef.h>


// ==========================================
// CONVERT ABSOLUTE DIRECTION TO RELATIVE
// ==========================================

static MazeRelativeDirection get_relative_direction(
    MazeDirection heading,
    MazeDirection direction
) {

    int difference =
        ((int)direction - (int)heading + 4) % 4;

    switch (difference) {

        case 0:
            return RELATIVE_STRAIGHT;

        case 1:
            return RELATIVE_RIGHT;

        case 2:
            return RELATIVE_BACK;

        case 3:
            return RELATIVE_LEFT;

        default:
            return RELATIVE_STRAIGHT;
    }
}


// ==========================================
// GET ARRIVAL HEADING
// ==========================================

static MazeDirection get_opposite_direction(
    MazeDirection direction
) {

    return (MazeDirection)(
        ((int)direction + 2) % 4
    );
}


// ==========================================
// INITIALIZE
// ==========================================

bool route_memory_init(
    RouteMemory *memory,
    uint16_t rootNode
) {

    if (
        memory == NULL ||
        rootNode >= MAX_MAZE_NODES
    ) {

        return false;
    }


    memset(
        memory,
        0,
        sizeof(*memory)
    );


    memory->root_node = rootNode;

    memory->current_node = rootNode;

    memory->initialized = true;


    return true;
}


// ==========================================
// RESET
// ==========================================

void route_memory_reset(
    RouteMemory *memory
) {

    if (
        memory == NULL ||
        !memory->initialized
    ) {
        return;
    }


    uint16_t rootNode =
        memory->root_node;


    route_memory_init(
        memory,
        rootNode
    );
}


// ==========================================
// RECORD COMPLETED EDGE TRAVERSAL
// ==========================================

bool route_memory_record_transition(
    RouteMemory *memory,
    const MazeMap *map,
    uint16_t fromNode,
    uint16_t toNode,
    uint16_t edgeId
) {

    if (
        memory == NULL ||
        map == NULL ||
        !memory->initialized ||
        fromNode >= map->nodeCount ||
        toNode >= map->nodeCount ||
        edgeId >= map->edgeCount ||
        fromNode == toNode
    ) {

        return false;
    }


    // ======================================
    // VALIDATE CURRENT LOCATION
    // ======================================

    if (
        memory->current_node != fromNode
    ) {

        return false;
    }


    // ======================================
    // READ EDGE
    // ======================================

    const MazeEdge *edge =
        maze_mapper_get_edge(
            map,
            edgeId
        );

    if (
        edge == NULL ||
        !isfinite(edge->length_mm) ||
        edge->length_mm <= 0.0
    ) {

        return false;
    }


    MazeDirection departureDirection;

    MazeDirection reverseDirection;


    // ======================================
    // DETERMINE TRAVEL ORIENTATION
    // ======================================

    if (
        edge->fromNode == fromNode &&
        edge->toNode == toNode
    ) {

        departureDirection =
            edge->fromDirection;

        reverseDirection =
            edge->toDirection;
    }

    else if (
        edge->toNode == fromNode &&
        edge->fromNode == toNode
    ) {

        departureDirection =
            edge->toDirection;

        reverseDirection =
            edge->fromDirection;
    }

    else {

        return false;
    }


    // ======================================
    // DETECT NORMAL BACKTRACK
    // ======================================

    if (memory->count > 0) {

        RouteMemoryEntry *last =
            &memory->entries[memory->count - 1];


        bool reverseOfLastMovement =
            last->edge_id == edgeId &&
            last->from_node == toNode &&
            last->to_node == fromNode;


        if (reverseOfLastMovement) {

            memory->count--;

            memory->current_node = toNode;

            return true;
        }
    }


    // ======================================
    // ENSURE PATH CONTINUITY
    // ======================================

    if (
        memory->count == 0 &&
        fromNode != memory->root_node
    ) {

        return false;
    }


    if (
        memory->count > 0 &&
        memory->entries[memory->count - 1].to_node != fromNode
    ) {

        return false;
    }


    // ======================================
    // CHECK CAPACITY
    // ======================================

    if (memory->count >= MAX_PATH_STEPS)
        return false;


    // ======================================
    // PUSH NEW MOVEMENT
    // ======================================

    RouteMemoryEntry *entry =
        &memory->entries[memory->count];


    entry->from_node = fromNode;

    entry->to_node = toNode;

    entry->edge_id = edgeId;

    entry->departure_direction =
        departureDirection;

    entry->reverse_direction =
        reverseDirection;

    entry->length_mm =
        edge->length_mm;


    memory->count++;

    memory->current_node = toNode;


    return true;
}


// ==========================================
// BUILD RETURN PLAN
// ==========================================

bool route_memory_build_return_plan(
    const RouteMemory *memory,
    MazeDirection currentHeading,
    PathPlan *plan
) {

    if (
        memory == NULL ||
        plan == NULL ||
        !memory->initialized ||
        currentHeading > DIRECTION_WEST ||
        memory->count > MAX_PATH_STEPS
    ) {

        return false;
    }


    memset(
        plan,
        0,
        sizeof(*plan)
    );


    // ======================================
    // SET PLAN INFORMATION
    // ======================================

    plan->mode =
        PATH_COST_SHORTEST_DISTANCE;

    plan->start_node =
        memory->current_node;

    plan->goal_node =
        memory->root_node;


    // Already at starting position.

    if (memory->count == 0) {

        plan->valid = true;

        return true;
    }


    MazeDirection heading =
        currentHeading;


    // ======================================
    // READ HISTORY BACKWARDS
    // ======================================

    for (
        int i = (int)memory->count - 1;
        i >= 0;
        i--
    ) {

        if (plan->step_count >= MAX_PATH_STEPS)
            return false;


        const RouteMemoryEntry *entry =
            &memory->entries[i];


        PathStep *step =
            &plan->steps[plan->step_count];


        // ----------------------------------
        // REVERSE MOVEMENT
        // ----------------------------------

        step->from_node =
            entry->to_node;

        step->to_node =
            entry->from_node;

        step->edge_id =
            entry->edge_id;

        step->direction =
            entry->reverse_direction;

        step->relative_direction =
            get_relative_direction(
                heading,
                entry->reverse_direction
            );

        step->distance_mm =
            entry->length_mm;


        // ----------------------------------
        // ESTIMATED RETURN TIME
        // ----------------------------------

        double turnTime = 0.0;

        int directionDifference =
            (
                (int)entry->reverse_direction -
                (int)heading +
                4
            ) % 4;


        if (directionDifference == 2) {

            turnTime =
                PATH_PLANNER_TURN_180_PENALTY_S;
        }

        else if (directionDifference != 0) {

            turnTime =
                PATH_PLANNER_TURN_90_PENALTY_S;
        }


        double travelTime =
            entry->length_mm /
            (
                PATH_PLANNER_CRUISE_SPEED_M_S *
                1000.0
            );


        step->estimated_time_s =
            travelTime + turnTime;


        // ----------------------------------
        // UPDATE PLAN TOTALS
        // ----------------------------------

        plan->total_distance_mm +=
            step->distance_mm;

        plan->estimated_time_s +=
            step->estimated_time_s;


        plan->step_count++;


        // ----------------------------------
        // UPDATE HEADING AFTER RETURN EDGE
        // ----------------------------------

        heading =
            get_opposite_direction(
                entry->departure_direction
            );
    }


    // ======================================
    // FINALIZE PLAN
    // ======================================

    plan->optimization_cost =
        plan->total_distance_mm;

    plan->valid = true;


    return true;
}


// ==========================================
// GET MEMORY COUNT
// ==========================================

uint16_t route_memory_get_count(
    const RouteMemory *memory
) {

    if (
        memory == NULL ||
        !memory->initialized
    ) {

        return 0;
    }


    return memory->count;
}


// ==========================================
// GET CURRENT NODE
// ==========================================

uint16_t route_memory_get_current_node(
    const RouteMemory *memory
) {

    if (
        memory == NULL ||
        !memory->initialized
    ) {

        return UINT16_MAX;
    }


    return memory->current_node;
}
