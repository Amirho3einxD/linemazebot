#include "maze_solver.h"

#include <string.h>
#include <stddef.h>


// ==========================================
// DFS DIRECTION PRIORITY
// ==========================================

// Prefer: Straight -> Left -> Right -> Back
static const MazeRelativeDirection DFS_PRIORITY[4] = {
    RELATIVE_STRAIGHT,
    RELATIVE_LEFT,
    RELATIVE_RIGHT,
    RELATIVE_BACK
};


// ==========================================
// HELPER: RESOLVE DIRECTION ALONG EDGE
// ==========================================

static bool resolve_edge_direction(
    const MazeMap *map,
    uint16_t fromNode,
    uint16_t expectedTarget,
    int16_t edgeId,
    MazeDirection *outDirection
) {

    if (
        map == NULL ||
        outDirection == NULL ||
        edgeId < 0 ||
        edgeId >= map->edgeCount
    ) {
        return false;
    }

    const MazeEdge *edge = maze_mapper_get_edge(map, (uint16_t)edgeId);
    if (edge == NULL)
        return false;

    if (edge->fromNode == fromNode && edge->toNode == expectedTarget) {
        *outDirection = edge->fromDirection;
        return true;
    }

    if (edge->toNode == fromNode && edge->fromNode == expectedTarget) {
        *outDirection = edge->toDirection;
        return true;
    }

    return false;
}


// ==========================================
// INITIALIZE DFS
// ==========================================

bool maze_solver_dfs_init(
    MazeDfsSolver *solver,
    uint16_t rootNode
) {

    if (solver == NULL || rootNode >= MAX_MAZE_NODES)
        return false;

    memset(solver, 0, sizeof(*solver));

    for (int i = 0; i < MAX_MAZE_NODES; i++) {
        solver->parent_node[i] = UINT16_MAX;
        solver->parent_edge[i] = -1;
    }

    solver->root_node = rootNode;
    solver->discovered[rootNode] = true;
    solver->back_edge_target = UINT16_MAX;
    solver->back_edge_id = -1;
    solver->must_return_on_back_edge = false;
    solver->initialized = true;

    return true;
}


// ==========================================
// REGISTER TRAVERSAL / NEW DISCOVERY
// ==========================================

bool maze_solver_dfs_register_discovery(
    MazeDfsSolver *solver,
    const MazeMap *map,
    uint16_t parentNode,
    uint16_t childNode,
    uint16_t connectingEdge
) {

    if (
        solver == NULL ||
        map == NULL ||
        !solver->initialized ||
        parentNode >= map->nodeCount ||
        childNode >= map->nodeCount ||
        parentNode >= MAX_MAZE_NODES ||
        childNode >= MAX_MAZE_NODES ||
        connectingEdge >= map->edgeCount ||
        parentNode == childNode
    ) {
        return false;
    }

    if (!solver->discovered[parentNode])
        return false;

    const MazeEdge *edge = maze_mapper_get_edge(map, connectingEdge);
    if (edge == NULL)
        return false;

    bool endpointsMatch =
        (edge->fromNode == parentNode && edge->toNode == childNode) ||
        (edge->fromNode == childNode && edge->toNode == parentNode);

    if (!endpointsMatch)
        return false;

    if (!solver->discovered[childNode]) {
        // First time reaching childNode: record DFS tree parent
        solver->parent_node[childNode] = parentNode;
        solver->parent_edge[childNode] = (int16_t)connectingEdge;
        solver->discovered[childNode] = true;
        solver->must_return_on_back_edge = false;
        solver->back_edge_target = UINT16_MAX;
        solver->back_edge_id = -1;
        return true;
    }

    // childNode was already discovered!
    // If this edge was just traversed for the first time (traversalCount == 1),
    // we have closed a cycle (back-edge). A physical robot must immediately
    // return across this back-edge so parentNode's remaining exits are not
    // abandoned and root_node does not terminate exploration prematurely.
    if (edge->traversalCount == 1) {
        solver->must_return_on_back_edge = true;
        solver->back_edge_target = parentNode;
        solver->back_edge_id = (int16_t)connectingEdge;
    } else {
        solver->must_return_on_back_edge = false;
        solver->back_edge_target = UINT16_MAX;
        solver->back_edge_id = -1;
    }

    return true;
}


// ==========================================
// SELECT NEXT DFS ACTION
// ==========================================

bool maze_solver_dfs_select(
    const MazeMap *map,
    const MazeDfsSolver *solver,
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
        currentNode >= MAX_MAZE_NODES ||
        heading > DIRECTION_WEST
    ) {
        return false;
    }

    const MazeNode *node = maze_mapper_get_node(map, currentNode);
    if (node == NULL)
        return false;

    // ======================================
    // CYCLE BACK-EDGE BOUNCE BACK
    // ======================================

    if (solver->must_return_on_back_edge) {
        MazeDirection bounceDir;
        if (resolve_edge_direction(
                map,
                currentNode,
                solver->back_edge_target,
                solver->back_edge_id,
                &bounceDir)) {
            return maze_solver_build_direction_decision(
                decision,
                SOLVER_ACTION_BACKTRACK,
                heading,
                bounceDir,
                solver->back_edge_id,
                true,
                solver->back_edge_target
            );
        }
    }

    // ======================================
    // SEARCH FOR UNEXPLORED OPEN EXITS
    // ======================================

    for (int i = 0; i < 4; i++) {

        MazeDirection direction =
            maze_mapper_relative_to_absolute(heading, DFS_PRIORITY[i]);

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
    // CHECK FOR UNKNOWN EXITS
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
    // ROOT COMPLETION
    // ======================================

    if (currentNode == solver->root_node) {
        maze_solver_build_terminal_decision(
            decision,
            SOLVER_ACTION_FINISHED
        );
        return true;
    }

    // ======================================
    // BACKTRACK TO DFS PARENT
    // ======================================

    int16_t parentEdge = solver->parent_edge[currentNode];
    uint16_t parentNode = solver->parent_node[currentNode];

    if (
        parentEdge < 0 ||
        parentEdge >= map->edgeCount ||
        parentNode >= map->nodeCount
    ) {
        maze_solver_build_terminal_decision(
            decision,
            SOLVER_ACTION_NEEDS_MAP_UPDATE
        );
        return true;
    }

    MazeDirection backDirection;
    if (!resolve_edge_direction(
            map, currentNode, parentNode, parentEdge, &backDirection)) {
        return false;
    }

    return maze_solver_build_direction_decision(
        decision,
        SOLVER_ACTION_BACKTRACK,
        heading,
        backDirection,
        parentEdge,
        true,
        parentNode
    );
}
