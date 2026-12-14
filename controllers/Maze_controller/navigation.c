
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


    memset(
        navigation,
        0,
        sizeof(*navigation)
    );


    // ======================================
    // INITIALIZE MAP
    // ======================================

    maze_mapper_init(&navigation->map);


    uint16_t rootNode = 0;

    bool created = false;


    if (
        !maze_mapper_add_or_get_node(
            &navigation->map,
            startX_mm,
            startY_mm,
            0.0,
            &rootNode,
            &created
        )
    ) {

        return false;
    }


    // ======================================
    // INITIALIZE SELECTED SOLVER
    // ======================================

    if (mode == NAV_MODE_DFS_EXPLORATION) {

        if (
            !maze_solver_dfs_init(
                &navigation->dfs,
                rootNode
            )
        ) {

            return false;
        }
    }


    else if (mode == NAV_MODE_TREMAUX_EXPLORATION) {

        if (
            !maze_solver_tremaux_init(
                &navigation->tremaux,
                rootNode
            )
        ) {

            return false;
        }
    }


    // ======================================
    // INITIALIZE NAVIGATION STATE
    // ======================================

    navigation->mode = mode;

    navigation->root_node = rootNode;

    navigation->current_node = rootNode;

    navigation->current_heading = startHeading;

    navigation->has_current_node = true;
    navigation->root_is_virtual = true;

    navigation->initialized = true;


    return true;
}


// ==========================================
// PROCESS NODE EXIT INFORMATION
// ==========================================

static bool update_node_exits(
    MazeMap *map,
    uint16_t nodeId,
    const MazeExitState exits[4]
) {

    if (
        map == NULL ||
        exits == NULL
    ) {

        return false;
    }


    for (int d = 0; d < 4; d++) {

        MazeExitState state = exits[d];


        if (
            state < EXIT_UNKNOWN ||
            state > EXIT_OPEN
        ) {

            return false;
        }


        // Unknown does not overwrite existing knowledge.

        if (state == EXIT_UNKNOWN)
            continue;


        if (
            !maze_mapper_set_exit_state(
                map,
                nodeId,
                (MazeDirection)d,
                state
            )
        ) {

            return false;
        }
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


    uint16_t sourceNode =
        navigation->pending_from_node;


    // The current Maze Mapper does not yet support
    // a self-loop edge connecting a node to itself.

    if (sourceNode == destinationNode)
        return false;


    // Direction from destination back to source.

    MazeDirection destinationBackDirection =
        (MazeDirection)(
            ((int)arrivalHeading + 2) % 4
        );


    // ======================================
    // CREATE OR UPDATE EDGE
    // ======================================

    uint16_t edgeId = 0;


    if (
        !maze_mapper_record_edge(
            &navigation->map,
            sourceNode,
            navigation->pending_departure_direction,
            destinationNode,
            destinationBackDirection,
            distance_mm,
            &edgeId
        )
    ) {

        return false;
    }


    // ======================================
    // MARK EDGE TRAVERSED
    // ======================================

    if (
        !maze_mapper_mark_edge_traversed(
            &navigation->map,
            edgeId
        )
    ) {

        return false;
    }


    // ======================================
    // REGISTER DFS DISCOVERY
    // ======================================

    if (
        navigation->mode ==
        NAV_MODE_DFS_EXPLORATION
    ) {

        if (
            !maze_solver_dfs_register_discovery(
                &navigation->dfs,
                &navigation->map,
                sourceNode,
                destinationNode,
                edgeId
            )
        ) {

            return false;
        }
    }


    // A speed-run route advances after
    // successfully completing one planned edge.

    if (
        navigation->mode ==
        NAV_MODE_SPEED_RUN
    ) {

        if (
            navigation->route_step_index >=
            navigation->speed_route.step_count
        ) {

            return false;
        }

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

    if (
        navigation == NULL ||
        decision == NULL
    ) {

        return false;
    }


    if (
        navigation->mode ==
        NAV_MODE_DFS_EXPLORATION
    ) {

        return maze_solver_dfs_select(
            &navigation->map,
            &navigation->dfs,
            navigation->current_node,
            navigation->current_heading,
            decision
        );
    }


    if (
        navigation->mode ==
        NAV_MODE_TREMAUX_EXPLORATION
    ) {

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

    if (
        navigation == NULL ||
        decision == NULL ||
        !decision->valid
    ) {

        return false;
    }


    if (
        decision->action !=
            SOLVER_ACTION_EXPLORE_NEW_EXIT &&
        decision->action !=
            SOLVER_ACTION_TRAVERSE_KNOWN_EDGE &&
        decision->action !=
            SOLVER_ACTION_BACKTRACK
    ) {

        return true;
    }


    navigation->pending_traversal = true;

    navigation->pending_from_node =
        navigation->current_node;

    navigation->pending_departure_direction =
        decision->absolute_direction;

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


    // --------------------------------------
    // Route completed
    // --------------------------------------

    if (
        navigation->route_step_index >=
        navigation->speed_route.step_count
    ) {

        maze_solver_build_terminal_decision(
            decision,
            SOLVER_ACTION_FINISHED
        );

        return true;
    }


    const PathStep *step =
        &navigation->speed_route.steps[
            navigation->route_step_index
        ];


    // --------------------------------------
    // Verify current node
    // --------------------------------------

    if (
        step->from_node !=
        navigation->current_node
    ) {

        maze_solver_build_terminal_decision(
            decision,
            SOLVER_ACTION_NEEDS_MAP_UPDATE
        );

        return true;
    }


    // --------------------------------------
    // Verify mapped edge
    // --------------------------------------

    const MazeEdge *edge =
        maze_mapper_get_edge(
            &navigation->map,
            step->edge_id
        );


    if (
        edge == NULL ||
        (
            edge->fromNode != step->from_node &&
            edge->toNode != step->from_node
        )
    ) {

        maze_solver_build_terminal_decision(
            decision,
            SOLVER_ACTION_NEEDS_MAP_UPDATE
        );

        return true;
    }


    return maze_solver_build_direction_decision(
        decision,
        SOLVER_ACTION_TRAVERSE_KNOWN_EDGE,
        navigation->current_heading,
        step->direction,
        (int16_t)step->edge_id,
        true,
        step->to_node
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


    memset(
        output,
        0,
        sizeof(*output)
    );

    output->current_node =
        navigation->current_node;


    // ======================================
    // WAIT FOR CONFIRMED NODE
    // ======================================

    if (!observation->node_confirmed) {

        output->valid = true;

        output->status =
            NAV_STATUS_WAITING_FOR_NODE;

        return true;
    }


    // ======================================
    // VALIDATE OBSERVATION
    // ======================================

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

    if (navigation->root_is_virtual && !navigation->pending_traversal &&
        navigation->map.nodeCount == 1 &&
        navigation->current_node == navigation->root_node) {
        MazeNode *root = &navigation->map.nodes[navigation->root_node];
        root->x_mm = observation->x_mm;
        root->y_mm = observation->y_mm;
        root->visitCount = 1;
        root->positionSamples = 1;
        currentNode = navigation->root_node;
        navigation->root_is_virtual = false;
    } else if (
        !maze_mapper_add_or_get_node(
            &navigation->map, observation->x_mm, observation->y_mm,
            MAZE_NODE_MATCH_TOLERANCE_MM, &currentNode, &newNode)) {
        output->status = NAV_STATUS_ERROR;
        return false;
    }


    // ======================================
    // COMPLETE PREVIOUS MOVEMENT
    // ======================================

    if (navigation->pending_traversal) {

        if (
            !complete_pending_traversal(
                navigation,
                currentNode,
                observation->heading,
                observation->distance_from_previous_mm
            )
        ) {

            output->status = NAV_STATUS_ERROR;

            return false;
        }
    }


    // ======================================
    // UPDATE MAP EXIT INFORMATION
    // ======================================

    if (
        !update_node_exits(
            &navigation->map,
            currentNode,
            observation->exits
        )
    ) {

        output->status = NAV_STATUS_ERROR;

        return false;
    }


    navigation->current_node = currentNode;

    navigation->current_heading =
        observation->heading;

    navigation->has_current_node = true;


    output->current_node = currentNode;

    output->new_node_created = newNode;


    // ======================================
    // GOAL DETECTED
    // ======================================

    if (observation->goal_detected) {

        maze_solver_build_terminal_decision(
            &output->decision,
            SOLVER_ACTION_FINISHED
        );

        output->status =
            NAV_STATUS_GOAL_REACHED;

        output->valid = true;

        return true;
    }


    // ======================================
    // SELECT NEXT ACTION
    // ======================================

    MazeSolverDecision decision = {0};

    bool decisionAvailable = false;


    if (
        navigation->mode ==
        NAV_MODE_SPEED_RUN
    ) {

        decisionAvailable =
            select_speed_run_action(
                navigation,
                &decision
            );
    }

    else {

        decisionAvailable =
            select_exploration_action(
                navigation,
                &decision
            );
    }


    if (!decisionAvailable) {

        output->status = NAV_STATUS_ERROR;

        return false;
    }


    output->decision = decision;


    // ======================================
    // HANDLE NAVIGATION RESULT
    // ======================================

    switch (decision.action) {

        case SOLVER_ACTION_EXPLORE_NEW_EXIT:

        case SOLVER_ACTION_TRAVERSE_KNOWN_EDGE:

        case SOLVER_ACTION_BACKTRACK:

            if (
                !register_pending_movement(
                    navigation,
                    &decision
                )
            ) {

                output->status = NAV_STATUS_ERROR;

                return false;
            }

            output->status =
                NAV_STATUS_DECISION_READY;

            break;


        case SOLVER_ACTION_FINISHED:

            output->status =
                NAV_STATUS_COMPLETE;

            break;


        case SOLVER_ACTION_NEEDS_MAP_UPDATE:

            output->status =
                NAV_STATUS_MAP_INCOMPLETE;

            break;


        case SOLVER_ACTION_NONE:

        default:

            output->status =
                NAV_STATUS_ERROR;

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


    if (
        !path_planner_find_route(
            &navigation->map,
            navigation->current_node,
            navigation->current_heading,
            goalNode,
            costMode,
            &navigation->speed_route
        )
    ) {

        return false;
    }


    navigation->route_step_index = 0;

    navigation->mode = NAV_MODE_SPEED_RUN;


    return true;
}


// ==========================================
// GET MAP
// ==========================================

const MazeMap *navigation_get_map(
    const Navigation *navigation
) {

    if (
        navigation == NULL ||
        !navigation->initialized
    ) {

        return NULL;
    }


    return &navigation->map;
}


// ==========================================
// GET PLANNED ROUTE
// ==========================================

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
// CONVERT ODOMETRY ANGLE TO CARDINAL
// ==========================================

bool navigation_heading_from_odom(
    double heading_rad,
    MazeDirection *direction
) {

    if (
        direction == NULL ||
        !isfinite(heading_rad)
    ) {

        return false;
    }


    // Odometry convention:
    // 0 rad     = +X = East
    // +PI / 2   = +Y = North
    // +PI       = -X = West
    // -PI / 2   = -Y = South


    long counterClockwiseQuarterTurns =
        lround(
            heading_rad /
            (MAZE_PI / 2.0)
        );


    int result =
        (1 - (int)counterClockwiseQuarterTurns) % 4;


    if (result < 0)
        result += 4;


    *direction = (MazeDirection)result;


    return true;
}
