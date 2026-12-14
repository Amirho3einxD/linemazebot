
#include "maze_solver.h"

#include <string.h>
#include <stddef.h>


// ==========================================
// BUILD DIRECTIONAL DECISION
// ==========================================

bool maze_solver_build_direction_decision(
    MazeSolverDecision *decision,
    MazeSolverAction action,
    MazeDirection heading,
    MazeDirection direction,
    int16_t edgeId,
    bool targetKnown,
    uint16_t targetNode
) {

    if (
        decision == NULL ||
        heading > DIRECTION_WEST ||
        direction > DIRECTION_WEST
    ) {
        return false;
    }


    memset(
        decision,
        0,
        sizeof(*decision)
    );


    // Difference between absolute directions
    int difference =
        ((int)direction - (int)heading + 4) % 4;


    // Convert absolute direction to relative direction
    switch (difference) {

        case 0:
            decision->relative_direction =
                RELATIVE_STRAIGHT;
            break;

        case 1:
            decision->relative_direction =
                RELATIVE_RIGHT;
            break;

        case 2:
            decision->relative_direction =
                RELATIVE_BACK;
            break;

        case 3:
            decision->relative_direction =
                RELATIVE_LEFT;
            break;

        default:
            return false;
    }


    decision->valid = true;

    decision->action = action;

    decision->absolute_direction = direction;

    decision->edge_id = edgeId;

    decision->target_known = targetKnown;

    decision->target_node =
        targetKnown ? targetNode : UINT16_MAX;


    return true;
}


// ==========================================
// BUILD TERMINAL DECISION
// ==========================================

void maze_solver_build_terminal_decision(
    MazeSolverDecision *decision,
    MazeSolverAction action
) {

    if (decision == NULL)
        return;

    memset(
        decision,
        0,
        sizeof(*decision)
    );

    decision->valid = true;

    decision->action = action;

    decision->edge_id = -1;

    decision->target_node = UINT16_MAX;

    decision->target_known = false;
}


// ==========================================
// GET DESTINATION OF AN EXISTING EDGE
// ==========================================

bool maze_solver_get_edge_target(
    const MazeMap *map,
    uint16_t currentNode,
    MazeDirection direction,
    int16_t *edgeId,
    uint16_t *targetNode
) {

    if (
        map == NULL ||
        edgeId == NULL ||
        targetNode == NULL ||
        currentNode >= map->nodeCount ||
        direction > DIRECTION_WEST
    ) {
        return false;
    }


    const MazeNode *node =
        maze_mapper_get_node(map, currentNode);

    if (node == NULL)
        return false;


    int16_t storedEdge =
        node->edgeByDirection[direction];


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

    if (edge == NULL)
        return false;


    // --------------------------------------
    // Current node is the starting endpoint
    // --------------------------------------

    if (edge->fromNode == currentNode) {

        if (edge->fromDirection != direction)
            return false;

        *targetNode = edge->toNode;
    }


    // --------------------------------------
    // Current node is the ending endpoint
    // --------------------------------------

    else if (edge->toNode == currentNode) {

        if (edge->toDirection != direction)
            return false;

        *targetNode = edge->fromNode;
    }


    else {

        return false;
    }


    *edgeId = storedEdge;

    return true;
}
