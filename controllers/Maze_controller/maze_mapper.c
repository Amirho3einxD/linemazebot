
#include "maze_mapper.h"

#include <math.h>
#include <string.h>
#include <limits.h>


// ==========================================
// INITIALIZE MAP
// ==========================================

void maze_mapper_init(MazeMap *map) {

    if (map == NULL)
        return;

    memset(map, 0, sizeof(*map));

    for (int i = 0; i < MAX_MAZE_NODES; i++) {

        for (int d = 0; d < 4; d++) {

            map->nodes[i].edgeByDirection[d] = -1;
        }
    }
}


// ==========================================
// FIND EXISTING NODE
// ==========================================

bool maze_mapper_find_node(
    const MazeMap *map,
    double x_mm,
    double y_mm,
    double tolerance_mm,
    uint16_t *nodeId
) {

    if (
        map == NULL ||
        nodeId == NULL ||
        !isfinite(x_mm) ||
        !isfinite(y_mm) ||
        !isfinite(tolerance_mm) ||
        tolerance_mm < 0.0
    ) {
        return false;
    }

    double bestDistanceSquared =
        tolerance_mm * tolerance_mm;

    bool found = false;

    for (uint16_t i = 0; i < map->nodeCount; i++) {

        const MazeNode *node = &map->nodes[i];

        if (!node->active)
            continue;

        double dx = node->x_mm - x_mm;
        double dy = node->y_mm - y_mm;

        double distanceSquared =
            dx * dx + dy * dy;

        if (
            distanceSquared <= bestDistanceSquared
        ) {

            bestDistanceSquared = distanceSquared;

            *nodeId = node->id;

            found = true;
        }
    }

    return found;
}


// ==========================================
// ADD OR GET NODE
// ==========================================

bool maze_mapper_add_or_get_node(
    MazeMap *map,
    double x_mm,
    double y_mm,
    double tolerance_mm,
    uint16_t *nodeId,
    bool *created
) {

    if (
        map == NULL ||
        nodeId == NULL ||
        created == NULL
    ) {
        return false;
    }

    *created = false;

    uint16_t existingId = 0;

    // --------------------------------------
    // Check whether node already exists
    // --------------------------------------

    if (
        maze_mapper_find_node(
            map,
            x_mm,
            y_mm,
            tolerance_mm,
            &existingId
        )
    ) {

        MazeNode *node = &map->nodes[existingId];

        if (
            node->visitCount < UINT32_MAX &&
            node->positionSamples < UINT32_MAX
        ) {

            node->visitCount++;

            // Running average position
            node->x_mm +=
                (x_mm - node->x_mm) /
                (double)(node->positionSamples + 1);

            node->y_mm +=
                (y_mm - node->y_mm) /
                (double)(node->positionSamples + 1);

            node->positionSamples++;
        }

        *nodeId = existingId;

        return true;
    }


    // --------------------------------------
    // Check capacity
    // --------------------------------------

    if (map->nodeCount >= MAX_MAZE_NODES)
        return false;


    // --------------------------------------
    // Create new node
    // --------------------------------------

    uint16_t id = map->nodeCount;

    MazeNode *node = &map->nodes[id];

    memset(node, 0, sizeof(*node));

    node->active = true;

    node->id = id;

    node->x_mm = x_mm;
    node->y_mm = y_mm;

    node->visitCount = 1;
    node->positionSamples = 1;

    for (int d = 0; d < 4; d++) {

        node->exitState[d] = EXIT_UNKNOWN;

        node->edgeByDirection[d] = -1;
    }

    map->nodeCount++;

    *nodeId = id;

    *created = true;

    return true;
}


// ==========================================
// UPDATE NODE EXIT INFORMATION
// ==========================================

bool maze_mapper_set_exit_state(
    MazeMap *map,
    uint16_t nodeId,
    MazeDirection direction,
    MazeExitState state
) {

    if (
        map == NULL ||
        nodeId >= map->nodeCount ||
        direction > DIRECTION_WEST ||
        state > EXIT_OPEN
    ) {
        return false;
    }

    MazeNode *node = &map->nodes[nodeId];

    if (!node->active)
        return false;

    // Do not overwrite an existing connection
    // as blocked.

    if (
        state == EXIT_BLOCKED &&
        node->edgeByDirection[direction] >= 0
    ) {
        return false;
    }

    node->exitState[direction] = state;

    return true;
}


bool maze_mapper_set_exit_heading(
    MazeMap *map,
    uint16_t nodeId,
    MazeDirection direction,
    double heading_rad
) {

    if (
        map == NULL ||
        nodeId >= map->nodeCount ||
        direction > DIRECTION_WEST ||
        !isfinite(heading_rad)
    ) {
        return false;
    }

    MazeNode *node = &map->nodes[nodeId];
    if (!node->active)
        return false;

    while (heading_rad > MAZE_PI)
        heading_rad -= 2.0 * MAZE_PI;
    while (heading_rad < -MAZE_PI)
        heading_rad += 2.0 * MAZE_PI;

    node->exitHeading_rad[direction] = heading_rad;
    node->hasExitHeading[direction] = true;
    return true;
}


// ==========================================
// CONVERT RELATIVE TO ABSOLUTE DIRECTION
// ==========================================

MazeDirection maze_mapper_relative_to_absolute(
    MazeDirection heading,
    MazeRelativeDirection relative
) {

    if (
        heading > DIRECTION_WEST ||
        relative > RELATIVE_BACK
    ) {
        return DIRECTION_NORTH;
    }

    int offset = 0;

    switch (relative) {

        case RELATIVE_LEFT:
            offset = -1;
            break;

        case RELATIVE_STRAIGHT:
            offset = 0;
            break;

        case RELATIVE_RIGHT:
            offset = 1;
            break;

        case RELATIVE_BACK:
            offset = 2;
            break;
    }

    int result = ((int)heading + offset + 4) % 4;

    return (MazeDirection)result;
}


// ==========================================
// RECORD EDGE
// ==========================================

bool maze_mapper_record_edge(
    MazeMap *map,
    uint16_t fromNode,
    MazeDirection fromDirection,
    uint16_t toNode,
    MazeDirection toDirection,
    double length_mm,
    uint16_t *edgeId
) {

    if (
        map == NULL ||
        edgeId == NULL ||
        fromNode >= map->nodeCount ||
        toNode >= map->nodeCount ||
        fromNode == toNode ||
        fromDirection > DIRECTION_WEST ||
        toDirection > DIRECTION_WEST ||
        !isfinite(length_mm) ||
        length_mm <= 0.0
    ) {
        return false;
    }

    MazeNode *from = &map->nodes[fromNode];
    MazeNode *to = &map->nodes[toNode];

    if (!from->active || !to->active)
        return false;

    int16_t fromEdge =
        from->edgeByDirection[fromDirection];

    int16_t toEdge =
        to->edgeByDirection[toDirection];


    // ======================================
    // CHECK EXISTING EDGE
    // ======================================

    if (
        fromEdge >= 0 &&
        fromEdge == toEdge &&
        fromEdge < map->edgeCount
    ) {

        MazeEdge *existing = &map->edges[fromEdge];

        if (
            !existing->active
        ) {
            return false;
        }

        // Allow reverse traversal during speed-run return:
        // If both endpoints match the edge endpoints (in either direction),
        // accept the traversal.
        bool isForward = (
            existing->fromNode == fromNode &&
            existing->toNode == toNode &&
            existing->fromDirection == fromDirection &&
            existing->toDirection == toDirection
        );
        bool isReverse = (
            existing->fromNode == toNode &&
            existing->toNode == fromNode &&
            existing->fromDirection == toDirection &&
            existing->toDirection == fromDirection
        );

        if (!isForward && !isReverse) {
            return false;
        }

        existing->length_mm +=
            (length_mm - existing->length_mm) /
            (double)(existing->lengthSamples + 1);

        if (existing->lengthSamples < UINT32_MAX)
            existing->lengthSamples++;

        from->exitState[fromDirection] = EXIT_OPEN;
        to->exitState[toDirection] = EXIT_OPEN;

        *edgeId = existing->id;

        return true;
    }


    // ======================================
    // REJECT DIRECTION CONFLICTS
    // ======================================

    // Allow reverse traversal during speed-run return.
    // Case 1: both endpoints have edges pointing to the same edge ID.
    if (
        fromEdge >= 0 &&
        toEdge >= 0 &&
        fromEdge == toEdge &&
        fromEdge < map->edgeCount
    ) {
        // Edge already exists with matching endpoints - accept the traversal
        MazeEdge *existing = &map->edges[fromEdge];
        existing->length_mm +=
            (length_mm - existing->length_mm) /
            (double)(existing->lengthSamples + 1);
        if (existing->lengthSamples < UINT32_MAX)
            existing->lengthSamples++;
        existing->traversalCount++;
        from->exitState[fromDirection] = EXIT_OPEN;
        to->exitState[toDirection] = EXIT_OPEN;
        *edgeId = existing->id;
        return true;
    }

    // Case 2: source has no edge in departure direction, but destination
    // has an edge in arrival direction (reverse traversal of an edge
    // recorded during exploration). If the edge at toEdge connects the
    // same two nodes, accept it.
    if (
        fromEdge < 0 &&
        toEdge >= 0 &&
        toEdge < map->edgeCount
    ) {
        MazeEdge *existing = &map->edges[toEdge];
        if (
            existing->active &&
            (
                (existing->fromNode == fromNode && existing->toNode == toNode) ||
                (existing->fromNode == toNode && existing->toNode == fromNode)
            )
        ) {
            existing->length_mm +=
                (length_mm - existing->length_mm) /
                (double)(existing->lengthSamples + 1);
            if (existing->lengthSamples < UINT32_MAX)
                existing->lengthSamples++;
            existing->traversalCount++;
            from->exitState[fromDirection] = EXIT_OPEN;
            to->exitState[toDirection] = EXIT_OPEN;
            *edgeId = existing->id;
            return true;
        }
    }

    if (
        fromEdge >= 0 ||
        toEdge >= 0 ||
        from->exitState[fromDirection] == EXIT_BLOCKED ||
        to->exitState[toDirection] == EXIT_BLOCKED
    ) {
        return false;
    }


    // ======================================
    // CHECK EDGE CAPACITY
    // ======================================

    if (map->edgeCount >= MAX_MAZE_EDGES)
        return false;


    // ======================================
    // CREATE NEW EDGE
    // ======================================

    uint16_t id = map->edgeCount;

    MazeEdge *edge = &map->edges[id];

    memset(edge, 0, sizeof(*edge));

    edge->active = true;

    edge->id = id;

    edge->fromNode = fromNode;
    edge->toNode = toNode;

    edge->fromDirection = fromDirection;
    edge->toDirection = toDirection;

    edge->length_mm = length_mm;

    edge->lengthSamples = 1;

    edge->traversalCount = 0;

    map->edgeCount++;


    // ======================================
    // CONNECT BOTH NODES
    // ======================================

    from->edgeByDirection[fromDirection] = (int16_t)id;

    to->edgeByDirection[toDirection] = (int16_t)id;

    from->exitState[fromDirection] = EXIT_OPEN;

    to->exitState[toDirection] = EXIT_OPEN;

    *edgeId = id;

    return true;
}


// ==========================================
// MARK EDGE TRAVERSED
// ==========================================

bool maze_mapper_mark_edge_traversed(
    MazeMap *map,
    uint16_t edgeId
) {

    if (
        map == NULL ||
        edgeId >= map->edgeCount
    ) {
        return false;
    }

    MazeEdge *edge = &map->edges[edgeId];

    if (!edge->active)
        return false;

    if (edge->traversalCount < UINT32_MAX)
        edge->traversalCount++;

    return true;
}


// ==========================================
// GET NODE
// ==========================================

const MazeNode *maze_mapper_get_node(
    const MazeMap *map,
    uint16_t nodeId
) {

    if (
        map == NULL ||
        nodeId >= map->nodeCount ||
        !map->nodes[nodeId].active
    ) {
        return NULL;
    }

    return &map->nodes[nodeId];
}


// ==========================================
// GET EDGE
// ==========================================

const MazeEdge *maze_mapper_get_edge(
    const MazeMap *map,
    uint16_t edgeId
) {

    if (
        map == NULL ||
        edgeId >= map->edgeCount ||
        !map->edges[edgeId].active
    ) {
        return NULL;
    }

    return &map->edges[edgeId];
}
