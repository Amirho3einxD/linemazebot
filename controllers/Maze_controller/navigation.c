#include "navigation.h"
#include "config.h"

#include <math.h>
#include <string.h>
#include <stddef.h>


// ==========================================
// CHECK NAVIGATION MODE
// ==========================================

static bool valid_navigation_mode(
    NavigationMode mode
) {

    return
        mode == NAV_MODE_DFS_EXPLORATION ||
        mode == NAV_MODE_TREMAUX_EXPLORATION ||
        mode == NAV_MODE_SPEED_RUN;
}


// ==========================================
// INITIALIZE NAVIGATION
// ==========================================

bool navigation_init(
    Navigation *navigation,
    NavigationMode mode,
    double startX_mm,
    double startY_mm,
    MazeDirection startHeading
) {

    if (
        navigation == NULL ||
        !valid_navigation_mode(mode) ||
        !isfinite(startX_mm) ||
        !isfinite(startY_mm) ||
        startHeading > DIRECTION_WEST
    ) {
        return false;
    }

    memset(navigation, 0, sizeof(*navigation));

    maze_mapper_init(&navigation->map);

    uint16_t rootNode = 0;
    bool created = false;

    if (!maze_mapper_add_or_get_node(
            &navigation->map,
            startX_mm,
            startY_mm,
            0.0,
            &rootNode,
            &created)) {
        return false;
    }

    // Preserve the real physical Start node (node 0):
    // departure corridor is open; the other three sides of the start pad are blocked.
    for (int d = 0; d < 4; d++) {
        MazeExitState st =
            ((MazeDirection)d == startHeading) ? EXIT_OPEN : EXIT_BLOCKED;
        maze_mapper_set_exit_state(&navigation->map, rootNode, (MazeDirection)d, st);
    }

    if (mode == NAV_MODE_DFS_EXPLORATION) {
        if (!maze_solver_dfs_init(&navigation->dfs, rootNode))
            return false;
    } else if (mode == NAV_MODE_TREMAUX_EXPLORATION) {
        if (!maze_solver_tremaux_init(&navigation->tremaux, rootNode))
            return false;
    }

    navigation->mode = mode;
    navigation->root_node = rootNode;
    navigation->current_node = rootNode;
    navigation->current_heading = startHeading;
    navigation->has_current_node = true;
    navigation->root_is_virtual = false;
    navigation->goal_found = false;
    navigation->goal_node = UINT16_MAX;
    // Outbound (Start -> Goal) explores with trial-and-error; the moment Goal is
    // found, stop exploring immediately and return directly to Start without error!
    navigation->continue_exploration_after_goal = false;

    // The robot leaves Start node 0 along startHeading toward the first junction
    navigation->pending_traversal = true;
    navigation->pending_from_node = rootNode;
    navigation->pending_departure_direction = startHeading;
    navigation->pending_distance_mm = 0.0;

    navigation->initialized = true;

    return true;
}


// ==========================================
// PROCESS NODE EXIT INFORMATION
// ==========================================

static bool update_node_exits(
    MazeMap *map,
    uint16_t nodeId,
    const MazeExitState exits[4],
    bool isNewNode
) {

    if (map == NULL || exits == NULL)
        return false;

    const MazeNode *node = maze_mapper_get_node(map, nodeId);
    if (node == NULL)
        return false;

    for (int d = 0; d < 4; d++) {

        MazeExitState state = exits[d];

        if (state < EXIT_UNKNOWN || state > EXIT_OPEN)
            return false;

        if (state == EXIT_UNKNOWN)
            continue;

        // Never downgrade a previously confirmed EXIT_OPEN or connected edge
        // to EXIT_BLOCKED (e.g., if a revisit approaches at a slight angle).
        if (
            state == EXIT_BLOCKED &&
            (node->edgeByDirection[d] >= 0 || node->exitState[d] == EXIT_OPEN)
        ) {
            continue;
        }

        // On revisits to an already-mapped node, never promote an already-confirmed
        // EXIT_BLOCKED slot to EXIT_OPEN (prevents non-90° Y-junctions approached at
        // 120° from injecting a phantom 4th exit into an unused cardinal slot!).
        // EXCEPTION: allow promotion when an edge already exists in that direction
        // (e.g., during Speed-Run return where the edge was recorded during exploration
        // but approached from the opposite direction).
        if (!isNewNode && node->exitState[d] == EXIT_BLOCKED && state == EXIT_OPEN) {
            if (node->edgeByDirection[d] < 0)
                continue;
        }

        if (!maze_mapper_set_exit_state(map, nodeId, (MazeDirection)d, state))
            return false;
    }

    return true;
}


// ==========================================
// COMPLETE PENDING EDGE TRAVERSAL
// ==========================================

static bool complete_pending_traversal(
    Navigation *navigation,
    uint16_t destinationNode,
    MazeDirection arrivalHeading,
    double distance_mm
) {

    if (
        navigation == NULL ||
        !navigation->pending_traversal ||
        !isfinite(distance_mm) ||
        distance_mm <= 0.0 ||
        arrivalHeading > DIRECTION_WEST
    ) {
        return false;
    }

    uint16_t sourceNode = navigation->pending_from_node;

    if (sourceNode == destinationNode)
        return false;

    MazeDirection destinationBackDirection =
        (MazeDirection)(((int)arrivalHeading + 2) % 4);

    uint16_t edgeId = 0;

    if (!maze_mapper_record_edge(
            &navigation->map,
            sourceNode,
            navigation->pending_departure_direction,
            destinationNode,
            destinationBackDirection,
            distance_mm,
            &edgeId)) {
        return false;
    }

    if (!maze_mapper_mark_edge_traversed(&navigation->map, edgeId))
        return false;

    if (navigation->mode == NAV_MODE_DFS_EXPLORATION) {
        if (!maze_solver_dfs_register_discovery(
                &navigation->dfs,
                &navigation->map,
                sourceNode,
                destinationNode,
                edgeId)) {
            return false;
        }
    } else if (navigation->mode == NAV_MODE_TREMAUX_EXPLORATION) {
        if (!maze_solver_tremaux_register_traversal(
                &navigation->tremaux,
                &navigation->map,
                sourceNode,
                destinationNode,
                edgeId)) {
            return false;
        }
    } else if (navigation->mode == NAV_MODE_SPEED_RUN) {
        if (navigation->route_step_index >= navigation->speed_route.step_count)
            return false;
        navigation->route_step_index++;
    }

    navigation->pending_traversal = false;
    navigation->pending_distance_mm = 0.0;

    return true;
}


// ==========================================
// PREPARE NEXT EXPLORATION DECISION
// ==========================================

static bool select_exploration_action(
    Navigation *navigation,
    MazeSolverDecision *decision
) {

    if (navigation == NULL || decision == NULL)
        return false;

    if (navigation->mode == NAV_MODE_DFS_EXPLORATION) {
        return maze_solver_dfs_select(
            &navigation->map,
            &navigation->dfs,
            navigation->current_node,
            navigation->current_heading,
            decision
        );
    }

    if (navigation->mode == NAV_MODE_TREMAUX_EXPLORATION) {
        return maze_solver_tremaux_select(
            &navigation->map,
            &navigation->tremaux,
            navigation->current_node,
            navigation->current_heading,
            decision
        );
    }

    return false;
}


// ==========================================
// REGISTER NEXT MOVEMENT
// ==========================================

static bool register_pending_movement(
    Navigation *navigation,
    const MazeSolverDecision *decision
) {

    if (navigation == NULL || decision == NULL || !decision->valid)
        return false;

    if (
        decision->action != SOLVER_ACTION_EXPLORE_NEW_EXIT &&
        decision->action != SOLVER_ACTION_TRAVERSE_KNOWN_EDGE &&
        decision->action != SOLVER_ACTION_BACKTRACK
    ) {
        return true;
    }

    navigation->pending_traversal = true;
    navigation->pending_from_node = navigation->current_node;
    navigation->pending_departure_direction = decision->absolute_direction;
    navigation->pending_distance_mm = 0.0;

    return true;
}


// ==========================================
// SELECT SPEED-RUN MOVEMENT
// ==========================================

static bool select_speed_run_action(
    Navigation *navigation,
    MazeSolverDecision *decision
) {

    if (
        navigation == NULL ||
        decision == NULL ||
        !navigation->speed_route.valid
    ) {
        return false;
    }

    if (navigation->route_step_index >= navigation->speed_route.step_count) {
        maze_solver_build_terminal_decision(decision, SOLVER_ACTION_FINISHED);
        return true;
    }

    const PathStep *step =
        &navigation->speed_route.steps[navigation->route_step_index];

    // During speed-run return (goal→start), we traverse edges in reverse
    // compared to exploration (start→goal). Accept if current_node matches
    // either endpoint.
    bool traversingForward = (step->from_node == navigation->current_node);
    bool traversingBackward = (step->to_node == navigation->current_node);

    if (!traversingForward && !traversingBackward) {
        maze_solver_build_terminal_decision(
            decision,
            SOLVER_ACTION_NEEDS_MAP_UPDATE
        );
        return true;
    }

    const MazeEdge *edge = maze_mapper_get_edge(&navigation->map, step->edge_id);

    if (
        edge == NULL ||
        (edge->fromNode != navigation->current_node && edge->toNode != navigation->current_node)
    ) {
        maze_solver_build_terminal_decision(
            decision,
            SOLVER_ACTION_NEEDS_MAP_UPDATE
        );
        return true;
    }

    // When traversing backward (return direction), reverse the direction
    // and target node.
    MazeDirection departureDir = step->direction;
    uint16_t targetNode = step->to_node;

    if (traversingBackward) {
        departureDir =
            (MazeDirection)(((int)step->direction + 2) % 4);
        targetNode = step->from_node;
    }

    return maze_solver_build_direction_decision(
        decision,
        SOLVER_ACTION_TRAVERSE_KNOWN_EDGE,
        navigation->current_heading,
        departureDir,
        (int16_t)step->edge_id,
        true,
        targetNode
    );
}


// ==========================================
// MAIN NAVIGATION UPDATE
// ==========================================

bool navigation_update(
    Navigation *navigation,
    const NavigationObservation *observation,
    NavigationOutput *output
) {

    if (
        navigation == NULL ||
        observation == NULL ||
        output == NULL ||
        !navigation->initialized
    ) {
        return false;
    }

    memset(output, 0, sizeof(*output));
    output->current_node = navigation->current_node;

    if (!observation->node_confirmed) {
        output->valid = true;
        output->status = NAV_STATUS_WAITING_FOR_NODE;
        return true;
    }

    if (
        !isfinite(observation->x_mm) ||
        !isfinite(observation->y_mm) ||
        observation->heading > DIRECTION_WEST
    ) {
        output->status = NAV_STATUS_ERROR;
        return false;
    }

    // ======================================
    // IDENTIFY CURRENT NODE
    // ======================================

    uint16_t currentNode = 0;
    bool newNode = false;
    bool matchedByTopology = false;
    MazeDirection effectiveArrivalHeading = observation->heading;

    // Topology-assisted match: if traversing an already-mapped edge (e.g.
    // during backtracking or speed-run), verify the known destination first.
    // When traversing in reverse (speed-run return), trust the edge topology
    // over odometry position since odometry drift can be large over long
    // distances. The edge topology is ground truth: if we departed from
    // pending_from_node in pending_departure_direction, the edge tells us
    // exactly which node we should arrive at.
    if (navigation->pending_traversal) {
        int16_t expectedEdge = -1;
        uint16_t expectedTarget = UINT16_MAX;

        if (maze_solver_get_edge_target(
                &navigation->map,
                navigation->pending_from_node,
                navigation->pending_departure_direction,
                &expectedEdge,
                &expectedTarget)) {
            const MazeNode *targetNode =
                maze_mapper_get_node(&navigation->map, expectedTarget);
            if (targetNode != NULL) {
                // Trust edge topology over odometry: if we know there's an
                // edge from pending_from_node in pending_departure_direction
                // leading to expectedTarget, then that's where we are,
                // regardless of odometry drift.
                currentNode = expectedTarget;
                newNode = false;
                matchedByTopology = true;

                // Align arrival heading to the known edge's stored endpoint
                // direction so backtracking and Speed-Run never mis-quantize!
                if (expectedEdge >= 0) {
                    const MazeEdge *edge = maze_mapper_get_edge(
                        &navigation->map,
                        (uint16_t)expectedEdge
                    );
                    if (edge != NULL) {
                        MazeDirection storedBackDir =
                            (edge->toNode == expectedTarget)
                                ? edge->toDirection
                                : edge->fromDirection;
                        effectiveArrivalHeading =
                            (MazeDirection)(((int)storedBackDir + 2) % 4);
                    }
                }
            }
        }
    }

    if (!matchedByTopology) {
        uint16_t candidateNode = 0;
        bool foundNearby = maze_mapper_find_node(
            &navigation->map,
            observation->x_mm,
            observation->y_mm,
            MAZE_NODE_MATCH_TOLERANCE_MM,
            &candidateNode
        );

        bool compatibleCandidate = false;
        if (foundNearby) {
            compatibleCandidate = true;
            if (navigation->pending_traversal) {
                const MazeNode *cand =
                    maze_mapper_get_node(&navigation->map, candidateNode);
                MazeDirection backDir =
                    (MazeDirection)(((int)effectiveArrivalHeading + 2) % 4);
                if (cand == NULL || candidateNode == navigation->pending_from_node) {
                    compatibleCandidate = false;
                } else if (cand->exitState[backDir] == EXIT_BLOCKED) {
                    compatibleCandidate = false;
                } else if (cand->edgeByDirection[backDir] >= 0) {
                    const MazeEdge *e = maze_mapper_get_edge(
                        &navigation->map,
                        (uint16_t)cand->edgeByDirection[backDir]
                    );
                    if (e == NULL ||
                        (e->fromNode != navigation->pending_from_node &&
                         e->toNode != navigation->pending_from_node)) {
                        compatibleCandidate = false;
                    }
                }
            }
        }

        if (compatibleCandidate) {
            currentNode = candidateNode;
            newNode = false;
        } else {
            if (!maze_mapper_add_or_get_node(
                    &navigation->map,
                    observation->x_mm,
                    observation->y_mm,
                    0.0,
                    &currentNode,
                    &newNode)) {
                output->status = NAV_STATUS_ERROR;
                return false;
            }
        }
    }

    // ======================================
    // COMPLETE PREVIOUS MOVEMENT
    // ======================================

    if (navigation->pending_traversal) {
        if (!complete_pending_traversal(
                navigation,
                currentNode,
                effectiveArrivalHeading,
                observation->distance_from_previous_mm)) {
            output->status = NAV_STATUS_ERROR;
            return false;
        }
    }

    // ======================================
    // UPDATE MAP EXIT INFORMATION
    // ======================================

    MazeExitState alignedExits[4];
    int headingShift =
        ((int)effectiveArrivalHeading - (int)observation->heading + 4) % 4;
    for (int d = 0; d < 4; d++) {
        alignedExits[(d + headingShift) % 4] = observation->exits[d];
    }

    if (!update_node_exits(&navigation->map, currentNode, alignedExits, newNode)) {
        output->status = NAV_STATUS_ERROR;
        return false;
    }

    navigation->current_node = currentNode;
    navigation->current_heading = effectiveArrivalHeading;
    navigation->has_current_node = true;

    output->current_node = currentNode;
    output->new_node_created = newNode;

    // ======================================
    // GOAL HANDLING
    // ======================================

    if (observation->goal_detected) {
        navigation->goal_found = true;
        navigation->goal_node = currentNode;
        output->goal_noted = true;

        if (
            navigation->mode == NAV_MODE_SPEED_RUN ||
            !navigation->continue_exploration_after_goal
        ) {
            maze_solver_build_terminal_decision(
                &output->decision,
                SOLVER_ACTION_FINISHED
            );
            output->status = NAV_STATUS_GOAL_REACHED;
            output->valid = true;
            return true;
        }
    }

    if (
        navigation->mode == NAV_MODE_SPEED_RUN &&
        navigation->speed_route.valid &&
        currentNode == navigation->speed_route.goal_node
    ) {
        maze_solver_build_terminal_decision(
            &output->decision,
            SOLVER_ACTION_FINISHED
        );
        output->status = NAV_STATUS_GOAL_REACHED;
        output->valid = true;
        return true;
    }

    // ======================================
    // SELECT NEXT ACTION
    // ======================================

    MazeSolverDecision decision = {0};
    bool decisionAvailable = false;

    if (navigation->mode == NAV_MODE_SPEED_RUN) {
        decisionAvailable = select_speed_run_action(navigation, &decision);
    } else {
        decisionAvailable = select_exploration_action(navigation, &decision);
    }

    if (!decisionAvailable) {
        output->status = NAV_STATUS_ERROR;
        return false;
    }

    output->decision = decision;

    switch (decision.action) {

        case SOLVER_ACTION_EXPLORE_NEW_EXIT:
        case SOLVER_ACTION_TRAVERSE_KNOWN_EDGE:
        case SOLVER_ACTION_BACKTRACK:
            if (!register_pending_movement(navigation, &decision)) {
                output->status = NAV_STATUS_ERROR;
                return false;
            }
            output->status = NAV_STATUS_DECISION_READY;
            break;

        case SOLVER_ACTION_FINISHED:
            output->status = NAV_STATUS_COMPLETE;
            break;

        case SOLVER_ACTION_NEEDS_MAP_UPDATE:
            output->status = NAV_STATUS_MAP_INCOMPLETE;
            break;

        case SOLVER_ACTION_NONE:
        default:
            output->status = NAV_STATUS_ERROR;
            return false;
    }

    output->valid = true;

    return true;
}


// ==========================================
// PLAN SPEED-RUN ROUTE
// ==========================================

bool navigation_plan_speed_run(
    Navigation *navigation,
    uint16_t goalNode,
    PathCostMode costMode
) {

    if (
        navigation == NULL ||
        !navigation->initialized ||
        !navigation->has_current_node ||
        navigation->pending_traversal
    ) {
        return false;
    }

    if (!path_planner_find_route(
            &navigation->map,
            navigation->current_node,
            navigation->current_heading,
            goalNode,
            costMode,
            &navigation->speed_route)) {
        return false;
    }

    navigation->route_step_index = 0;
    navigation->mode = NAV_MODE_SPEED_RUN;

    return true;
}


// ==========================================
// LAUNCH FIRST DECISION OF SPEED-RUN ROUTE
// ==========================================

bool navigation_get_next_speed_run_decision(
    Navigation *navigation,
    NavigationOutput *output
) {

    if (
        navigation == NULL ||
        output == NULL ||
        !navigation->initialized ||
        navigation->mode != NAV_MODE_SPEED_RUN ||
        !navigation->speed_route.valid
    ) {
        return false;
    }

    memset(output, 0, sizeof(*output));
    output->current_node = navigation->current_node;

    MazeSolverDecision decision = {0};
    if (!select_speed_run_action(navigation, &decision)) {
        output->status = NAV_STATUS_ERROR;
        return false;
    }

    output->decision = decision;

    if (decision.action == SOLVER_ACTION_TRAVERSE_KNOWN_EDGE) {
        if (!register_pending_movement(navigation, &decision)) {
            output->status = NAV_STATUS_ERROR;
            return false;
        }
        output->status = NAV_STATUS_DECISION_READY;
    } else if (decision.action == SOLVER_ACTION_FINISHED) {
        output->status = NAV_STATUS_GOAL_REACHED;
    } else if (decision.action == SOLVER_ACTION_NEEDS_MAP_UPDATE) {
        output->status = NAV_STATUS_MAP_INCOMPLETE;
    } else {
        output->status = NAV_STATUS_ERROR;
        return false;
    }

    output->valid = true;
    return true;
}


// ==========================================
// GET MAP AND ROUTE
// ==========================================

const MazeMap *navigation_get_map(
    const Navigation *navigation
) {

    if (navigation == NULL || !navigation->initialized)
        return NULL;

    return &navigation->map;
}


const PathPlan *navigation_get_route(
    const Navigation *navigation
) {

    if (
        navigation == NULL ||
        !navigation->initialized ||
        !navigation->speed_route.valid
    ) {
        return NULL;
    }

    return &navigation->speed_route;
}


// ==========================================
// ODOMETRY <-> CARDINAL CONVERSIONS
// ==========================================

bool navigation_heading_from_odom(
    double heading_rad,
    MazeDirection *direction
) {

    if (direction == NULL || !isfinite(heading_rad))
        return false;

    // 0 = East (+X), +PI/2 = North (+Y), +/-PI = West (-X), -PI/2 = South (-Y)
    long ccwQuarters = lround(heading_rad / (MAZE_PI / 2.0));
    int result = (int)ccwQuarters % 4;

    if (result < 0)
        result += 4;

    *direction = (MazeDirection)result;

    return true;
}


double navigation_cardinal_to_odom_rad(
    MazeDirection direction
) {

    switch (direction) {
        case DIRECTION_EAST:  return 0.0;
        case DIRECTION_NORTH: return MAZE_PI / 2.0;
        case DIRECTION_WEST:  return MAZE_PI;
        case DIRECTION_SOUTH: return -MAZE_PI / 2.0;
        default:              return 0.0;
    }
}
