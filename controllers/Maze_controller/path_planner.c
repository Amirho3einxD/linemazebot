
#include "path_planner.h"

#include <math.h>
#include <string.h>
#include <stddef.h>


// ==========================================
// EXPANDED GRAPH STATE
// ==========================================

// Every node has four possible heading states.

#define PATH_STATE_COUNT (MAX_MAZE_NODES * 4)


// ==========================================
// GET STATE INDEX
// ==========================================

static int get_state_index(
    uint16_t node,
    MazeDirection heading
) {

    return (int)node * 4 + (int)heading;
}


// ==========================================
// CONVERT ABSOLUTE TO RELATIVE DIRECTION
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
// ESTIMATE TURN TIME
// ==========================================

static double get_turn_penalty(
    MazeDirection heading,
    MazeDirection direction
) {

    int difference =
        ((int)direction - (int)heading + 4) % 4;

    if (difference == 0)
        return 0.0;

    if (difference == 2)
        return PATH_PLANNER_TURN_180_PENALTY_S;

    return PATH_PLANNER_TURN_90_PENALTY_S;
}


// ==========================================
// RESOLVE A KNOWN EDGE
// ==========================================

static bool get_edge_transition(
    const MazeMap *map,
    uint16_t currentNode,
    MazeDirection direction,
    int16_t *edgeId,
    uint16_t *targetNode,
    MazeDirection *arrivalHeading,
    double *length_mm
) {

    if (
        map == NULL ||
        currentNode >= map->nodeCount ||
        direction > DIRECTION_WEST ||
        edgeId == NULL ||
        targetNode == NULL ||
        arrivalHeading == NULL ||
        length_mm == NULL
    ) {
        return false;
    }


    const MazeNode *source =
        maze_mapper_get_node(
            map,
            currentNode
        );

    if (
        source == NULL ||
        source->exitState[direction] != EXIT_OPEN
    ) {
        return false;
    }


    int16_t storedEdge =
        source->edgeByDirection[direction];


    // Unknown or unconnected exits cannot be planned.

    if (
        storedEdge < 0 ||
        storedEdge >= map->edgeCount
    ) {
        return false;
    }


    const MazeEdge *edge =
        maze_mapper_get_edge(
            map,
            (uint16_t)storedEdge
        );

    if (
        edge == NULL ||
        !isfinite(edge->length_mm) ||
        edge->length_mm <= 0.0
    ) {
        return false;
    }


    MazeDirection backDirection;


    // --------------------------------------
    // Traverse fromNode -> toNode
    // --------------------------------------

    if (edge->fromNode == currentNode) {

        if (edge->fromDirection != direction)
            return false;

        *targetNode = edge->toNode;

        backDirection = edge->toDirection;
    }


    // --------------------------------------
    // Traverse toNode -> fromNode
    // --------------------------------------

    else if (edge->toNode == currentNode) {

        if (edge->toDirection != direction)
            return false;

        *targetNode = edge->fromNode;

        backDirection = edge->fromDirection;
    }


    else {

        return false;
    }


    if (
        *targetNode >= map->nodeCount ||
        backDirection > DIRECTION_WEST
    ) {
        return false;
    }


    const MazeNode *target =
        maze_mapper_get_node(
            map,
            *targetNode
        );

    if (
        target == NULL ||
        target->edgeByDirection[backDirection] != storedEdge
    ) {
        return false;
    }


    // Heading points forward at the destination.
    // BackDirection points toward the previous node.

    *arrivalHeading =
        (MazeDirection)(
            ((int)backDirection + 2) % 4
        );


    *edgeId = storedEdge;

    *length_mm = edge->length_mm;


    return true;
}


// ==========================================
// FIND OPTIMAL PATH
// DIJKSTRA ON NODE + HEADING STATES
// ==========================================

bool path_planner_find_route(
    const MazeMap *map,
    uint16_t startNode,
    MazeDirection startHeading,
    uint16_t goalNode,
    PathCostMode mode,
    PathPlan *plan
) {

    if (
        map == NULL ||
        plan == NULL ||
        map->nodeCount > MAX_MAZE_NODES ||
        map->edgeCount > MAX_MAZE_EDGES ||
        startNode >= map->nodeCount ||
        goalNode >= map->nodeCount ||
        startHeading > DIRECTION_WEST ||
        (
            mode != PATH_COST_SHORTEST_DISTANCE &&
            mode != PATH_COST_FASTEST_TIME
        ) ||
        !isfinite(PATH_PLANNER_CRUISE_SPEED_M_S) ||
        PATH_PLANNER_CRUISE_SPEED_M_S <= 0.0
    ) {

        return false;
    }


    memset(
        plan,
        0,
        sizeof(*plan)
    );


    if (
        maze_mapper_get_node(map, startNode) == NULL ||
        maze_mapper_get_node(map, goalNode) == NULL
    ) {
        return false;
    }


    plan->mode = mode;

    plan->start_node = startNode;

    plan->goal_node = goalNode;


    // ======================================
    // START ALREADY EQUALS GOAL
    // ======================================

    if (startNode == goalNode) {

        plan->valid = true;

        return true;
    }


    // ======================================
    // DIJKSTRA ARRAYS (STATIC FOR MCU STACK SAFETY)
    // ======================================

    static double distances[PATH_STATE_COUNT];
    static bool visited[PATH_STATE_COUNT];
    static int previousState[PATH_STATE_COUNT];
    static int16_t previousEdge[PATH_STATE_COUNT];
    static uint8_t previousDirection[PATH_STATE_COUNT];


    for (int i = 0; i < PATH_STATE_COUNT; i++) {

        distances[i] = HUGE_VAL;

        visited[i] = false;

        previousState[i] = -1;

        previousEdge[i] = -1;

        previousDirection[i] = 0;
    }


    int stateCount = map->nodeCount * 4;


    int startState =
        get_state_index(
            startNode,
            startHeading
        );


    distances[startState] = 0.0;


    // ======================================
    // DIJKSTRA MAIN LOOP
    // ======================================

    int goalState = -1;


    for (int iteration = 0; iteration < stateCount; iteration++) {

        int currentState = -1;

        double minimumDistance = HUGE_VAL;


        // ----------------------------------
        // Find nearest unvisited state
        // ----------------------------------

        for (int i = 0; i < stateCount; i++) {

            if (
                !visited[i] &&
                distances[i] < minimumDistance
            ) {

                minimumDistance = distances[i];

                currentState = i;
            }
        }


        // No reachable states remain.

        if (currentState < 0)
            break;


        visited[currentState] = true;


        uint16_t currentNode =
            (uint16_t)(currentState / 4);

        MazeDirection currentHeading =
            (MazeDirection)(currentState % 4);


        // ----------------------------------
        // Goal reached
        // ----------------------------------

        if (currentNode == goalNode) {

            goalState = currentState;

            break;
        }


        const MazeNode *node =
            maze_mapper_get_node(
                map,
                currentNode
            );

        if (node == NULL)
            continue;


        // ==================================
        // EXAMINE FOUR POSSIBLE EXITS
        // ==================================

        for (int d = 0; d < 4; d++) {

            MazeDirection direction =
                (MazeDirection)d;


            if (
                node->exitState[direction] !=
                EXIT_OPEN
            ) {
                continue;
            }


            int16_t edgeId = -1;

            uint16_t targetNode = UINT16_MAX;

            MazeDirection arrivalHeading =
                DIRECTION_NORTH;

            double length_mm = 0.0;


            if (
                !get_edge_transition(
                    map,
                    currentNode,
                    direction,
                    &edgeId,
                    &targetNode,
                    &arrivalHeading,
                    &length_mm
                )
            ) {
                continue;
            }


            int nextState =
                get_state_index(
                    targetNode,
                    arrivalHeading
                );


            if (
                nextState < 0 ||
                nextState >= stateCount ||
                visited[nextState]
            ) {
                continue;
            }


            // ==================================
            // CALCULATE EDGE COST
            // ==================================

            double turnTime =
                get_turn_penalty(
                    currentHeading,
                    direction
                );


            double travelTime =
                length_mm /
                (
                    PATH_PLANNER_CRUISE_SPEED_M_S *
                    1000.0
                );


            double edgeTime =
                travelTime + turnTime;


            double edgeCost;


            if (mode == PATH_COST_SHORTEST_DISTANCE) {

                edgeCost = length_mm;

            } else {

                edgeCost = edgeTime;
            }


            double candidateDistance =
                distances[currentState] + edgeCost;


            // ==================================
            // RELAX EDGE
            // ==================================

            if (
                candidateDistance <
                distances[nextState]
            ) {

                distances[nextState] =
                    candidateDistance;

                previousState[nextState] =
                    currentState;

                previousEdge[nextState] =
                    edgeId;

                previousDirection[nextState] =
                    (uint8_t)direction;
            }
        }
    }


    // ======================================
    // NO ROUTE FOUND
    // ======================================

    if (goalState < 0) {

        plan->valid = false;

        return false;
    }


    // ======================================
    // RECONSTRUCT ROUTE (STATIC FOR MCU STACK SAFETY)
    // ======================================

    static PathStep reverseSteps[MAX_PATH_STEPS];

    int reverseCount = 0;

    int currentState = goalState;


    while (currentState != startState) {

        if (reverseCount >= MAX_PATH_STEPS)
            return false;


        int parentState =
            previousState[currentState];

        if (parentState < 0)
            return false;


        uint16_t fromNode =
            (uint16_t)(parentState / 4);

        uint16_t toNode =
            (uint16_t)(currentState / 4);


        MazeDirection headingBefore =
            (MazeDirection)(parentState % 4);


        MazeDirection direction =
            (MazeDirection)previousDirection[currentState];


        int16_t edgeId =
            previousEdge[currentState];


        if (
            edgeId < 0 ||
            edgeId >= map->edgeCount
        ) {
            return false;
        }


        const MazeEdge *edge =
            maze_mapper_get_edge(
                map,
                (uint16_t)edgeId
            );

        if (edge == NULL)
            return false;


        double turnTime =
            get_turn_penalty(
                headingBefore,
                direction
            );


        double travelTime =
            edge->length_mm /
            (
                PATH_PLANNER_CRUISE_SPEED_M_S *
                1000.0
            );


        PathStep *step =
            &reverseSteps[reverseCount];


        step->from_node = fromNode;

        step->to_node = toNode;

        step->edge_id = (uint16_t)edgeId;

        step->direction = direction;

        step->relative_direction =
            get_relative_direction(
                headingBefore,
                direction
            );

        step->distance_mm =
            edge->length_mm;

        step->estimated_time_s =
            travelTime + turnTime;


        reverseCount++;

        currentState = parentState;
    }


    // ======================================
    // REVERSE TO FORWARD ROUTE ORDER
    // ======================================

    plan->step_count =
        (uint16_t)reverseCount;


    for (int i = 0; i < reverseCount; i++) {

        plan->steps[i] =
            reverseSteps[reverseCount - 1 - i];


        plan->total_distance_mm +=
            plan->steps[i].distance_mm;

        plan->estimated_time_s +=
            plan->steps[i].estimated_time_s;
    }


    // ======================================
    // FINALIZE PLAN
    // ======================================

    plan->optimization_cost =
        distances[goalState];

    plan->valid = true;


    return true;
}
