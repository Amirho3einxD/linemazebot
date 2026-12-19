#include "maze_solver.h"

#include <string.h>
#include <stddef.h>


// ==========================================
// TREMAUX DIRECTION PRIORITY
// ==========================================

// Prefer: Straight -> Left -> Right -> Back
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

    if (solver == NULL || rootNode >= MAX_MAZE_NODES)
        return false;

    memset(solver, 0, sizeof(*solver));

    solver->root_node = rootNode;
    solver->visited[rootNode] = true;
    solver->last_from_node = UINT16_MAX;
    solver->last_edge_id = -1;
    solver->must_turn_back = false;
    solver->initialized = true;

    return true;
}


// ==========================================
// REGISTER COMPLETED EDGE TRAVERSAL
// ==========================================

bool maze_solver_tremaux_register_traversal(
    MazeTremauxSolver *solver,
    const MazeMap *map,
    uint16_t fromNode,
    uint16_t toNode,
    uint16_t connectingEdge
) {

    if (
        solver == NULL ||
        map == NULL ||
        !solver->initialized ||
        fromNode >= map->nodeCount ||
        toNode >= map->nodeCount ||
        fromNode >= MAX_MAZE_NODES ||
        toNode >= MAX_MAZE_NODES ||
        connectingEdge >= map->edgeCount ||
        fromNode == toNode
    ) {
        return false;
    }

    const MazeEdge *edge = maze_mapper_get_edge(map, connectingEdge);
    if (edge == NULL)
        return false;

    bool endpointsMatch =
        (edge->fromNode == fromNode && edge->toNode == toNode) ||
        (edge->fromNode == toNode && edge->toNode == fromNode);

    if (!endpointsMatch)
        return false;

    // Genuine Tremaux Rule 1:
    // If arriving at an already-visited junction along a 1-marked edge,
    // immediately turn back along that same edge (making it 2-marked).
    if (solver->visited[toNode] && edge->traversalCount == 1) {
        solver->must_turn_back = true;
        solver->last_from_node = fromNode;
        solver->last_edge_id = (int16_t)connectingEdge;
    } else {
        solver->must_turn_back = false;
        solver->last_from_node = fromNode;
        solver->last_edge_id = (int16_t)connectingEdge;
        solver->visited[toNode] = true;
    }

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

    const MazeNode *node = maze_mapper_get_node(map, currentNode);
    if (node == NULL)
        return false;

    // ======================================
    // TREMAUX RULE 1: TURN BACK ON CYCLE
    // ======================================

    if (
        solver->must_turn_back &&
        solver->last_edge_id >= 0 &&
        solver->last_edge_id < map->edgeCount
    ) {
        const MazeEdge *edge =
            maze_mapper_get_edge(map, (uint16_t)solver->last_edge_id);

        if (edge != NULL) {
            MazeDirection turnBackDir;
            bool validDir = false;

            if (edge->fromNode == currentNode &&
                edge->toNode == solver->last_from_node) {
                turnBackDir = edge->fromDirection;
                validDir = true;
            } else if (edge->toNode == currentNode &&
                       edge->fromNode == solver->last_from_node) {
                turnBackDir = edge->toDirection;
                validDir = true;
            }

            if (validDir) {
                return maze_solver_build_direction_decision(
                    decision,
                    SOLVER_ACTION_BACKTRACK,
                    heading,
                    turnBackDir,
                    solver->last_edge_id,
                    true,
                    solver->last_from_node
                );
            }
        }
    }

    // ======================================
    // FIRST PASS: UNTRAVERSED EXITS (MARK 0)
    // ======================================

    for (int i = 0; i < 4; i++) {

        MazeDirection direction =
            maze_mapper_relative_to_absolute(heading, TREMAUX_PRIORITY[i]);

        if (node->exitState[direction] != EXIT_OPEN)
            continue;

        int16_t edgeIndex = node->edgeByDirection[direction];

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

        if (edgeIndex < 0 || edgeIndex >= map->edgeCount) {
            maze_solver_build_terminal_decision(
                decision,
                SOLVER_ACTION_NEEDS_MAP_UPDATE
            );
            return true;
        }

        const MazeEdge *edge = maze_mapper_get_edge(map, (uint16_t)edgeIndex);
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

            if (!maze_solver_get_edge_target(
                    map, currentNode, direction, &selectedEdge, &targetNode)) {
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
    // SECOND PASS: ONCE-TRAVERSED EXITS (MARK 1)
    // ======================================

    for (int i = 0; i < 4; i++) {

        MazeDirection direction =
            maze_mapper_relative_to_absolute(heading, TREMAUX_PRIORITY[i]);

        if (node->exitState[direction] != EXIT_OPEN)
            continue;

        int16_t edgeIndex = node->edgeByDirection[direction];
        if (edgeIndex < 0 || edgeIndex >= map->edgeCount)
            continue;

        const MazeEdge *edge = maze_mapper_get_edge(map, (uint16_t)edgeIndex);
        if (edge == NULL || edge->traversalCount != 1)
            continue;

        int16_t selectedEdge = -1;
        uint16_t targetNode = UINT16_MAX;

        if (!maze_solver_get_edge_target(
                map, currentNode, direction, &selectedEdge, &targetNode)) {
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

    maze_solver_build_terminal_decision(
        decision,
        SOLVER_ACTION_NEEDS_MAP_UPDATE
    );

    return true;
}
