
#include "maze_solver.h"

#include <stddef.h>


// ==========================================
// TREMAUX DIRECTION PRIORITY
// ==========================================

// Prefer:
// 1. Straight
// 2. Left
// 3. Right
// 4. Back

static const MazeRelativeDirection TREMAUX_PRIORITY[4] = {

    RELATIVE_STRAIGHT,
    RELATIVE_LEFT,
    RELATIVE_RIGHT,
    RELATIVE_BACK

};


// ==========================================
// INITIALIZE TREMAUX
// ==========================================

bool maze_solver_tremaux_init(
    MazeTremauxSolver *solver,
    uint16_t rootNode
) {

    if (
        solver == NULL ||
        rootNode >= MAX_MAZE_NODES
    ) {
        return false;
    }


    solver->initialized = true;

    solver->root_node = rootNode;


    return true;
}


// ==========================================
// SELECT NEXT TREMAUX ACTION
// ==========================================

bool maze_solver_tremaux_select(
    const MazeMap *map,
    const MazeTremauxSolver *solver,
    uint16_t currentNode,
    MazeDirection heading,
    MazeSolverDecision *decision
) {

    if (
        map == NULL ||
        solver == NULL ||
        decision == NULL ||
        !solver->initialized ||
        currentNode >= map->nodeCount ||
        heading > DIRECTION_WEST
    ) {
        return false;
    }


    const MazeNode *node =
        maze_mapper_get_node(
            map,
            currentNode
        );

    if (node == NULL)
        return false;


    // ======================================
    // FIRST PASS:
    // FIND UNTRAVERSED EXITS (MARK 0)
    // ======================================

    for (int i = 0; i < 4; i++) {

        MazeDirection direction =
            maze_mapper_relative_to_absolute(
                heading,
                TREMAUX_PRIORITY[i]
            );


        if (
            node->exitState[direction] !=
            EXIT_OPEN
        ) {
            continue;
        }


        int16_t edgeIndex =
            node->edgeByDirection[direction];


        // ----------------------------------
        // NEW OPEN EXIT: ZERO MARKS
        // ----------------------------------

        if (edgeIndex == -1) {

            return maze_solver_build_direction_decision(
                decision,
                SOLVER_ACTION_EXPLORE_NEW_EXIT,
                heading,
                direction,
                -1,
                false,
                UINT16_MAX
            );
        }


        if (
            edgeIndex < 0 ||
            edgeIndex >= map->edgeCount
        ) {

            maze_solver_build_terminal_decision(
                decision,
                SOLVER_ACTION_NEEDS_MAP_UPDATE
            );

            return true;
        }


        const MazeEdge *edge =
            maze_mapper_get_edge(
                map,
                (uint16_t)edgeIndex
            );

        if (edge == NULL) {

            maze_solver_build_terminal_decision(
                decision,
                SOLVER_ACTION_NEEDS_MAP_UPDATE
            );

            return true;
        }


        if (edge->traversalCount == 0) {

            int16_t selectedEdge = -1;

            uint16_t targetNode = UINT16_MAX;

            if (
                !maze_solver_get_edge_target(
                    map,
                    currentNode,
                    direction,
                    &selectedEdge,
                    &targetNode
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
                heading,
                direction,
                selectedEdge,
                true,
                targetNode
            );
        }
    }


    // ======================================
    // SECOND PASS:
    // FIND ONCE-TRAVERSED EXITS (MARK 1)
    // ======================================

    for (int i = 0; i < 4; i++) {

        MazeDirection direction =
            maze_mapper_relative_to_absolute(
                heading,
                TREMAUX_PRIORITY[i]
            );


        if (
            node->exitState[direction] !=
            EXIT_OPEN
        ) {
            continue;
        }


        int16_t edgeIndex =
            node->edgeByDirection[direction];


        if (
            edgeIndex < 0 ||
            edgeIndex >= map->edgeCount
        ) {
            continue;
        }


        const MazeEdge *edge =
            maze_mapper_get_edge(
                map,
                (uint16_t)edgeIndex
            );

        if (
            edge == NULL ||
            edge->traversalCount != 1
        ) {
            continue;
        }


        int16_t selectedEdge = -1;

        uint16_t targetNode = UINT16_MAX;

        if (
            !maze_solver_get_edge_target(
                map,
                currentNode,
                direction,
                &selectedEdge,
                &targetNode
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
            SOLVER_ACTION_BACKTRACK,
            heading,
            direction,
            selectedEdge,
            true,
            targetNode
        );
    }


    // ======================================
    // UNKNOWN EXIT CHECK
    // ======================================

    for (int d = 0; d < 4; d++) {

        if (node->exitState[d] == EXIT_UNKNOWN) {

            maze_solver_build_terminal_decision(
                decision,
                SOLVER_ACTION_NEEDS_MAP_UPDATE
            );

            return true;
        }
    }


    // ======================================
    // COMPLETION CHECK
    // ======================================

    if (currentNode == solver->root_node) {

        maze_solver_build_terminal_decision(
            decision,
            SOLVER_ACTION_FINISHED
        );

        return true;
    }


    // No safe unexplored or once-marked exit
    // is currently available.

    maze_solver_build_terminal_decision(
        decision,
        SOLVER_ACTION_NEEDS_MAP_UPDATE
    );


    return true;
}
