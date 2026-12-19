
#ifndef MAZE_MAPPER_H
#define MAZE_MAPPER_H

#include <stdbool.h>
#include <stdint.h>

#include "config.h"


// ==========================================
// ABSOLUTE DIRECTIONS
// ==========================================

// Clockwise direction order
typedef enum {

    DIRECTION_NORTH = 0,
    DIRECTION_EAST  = 1,
    DIRECTION_SOUTH = 2,
    DIRECTION_WEST  = 3

} MazeDirection;


// ==========================================
// RELATIVE DIRECTIONS
// ==========================================

typedef enum {

    RELATIVE_LEFT,
    RELATIVE_STRAIGHT,
    RELATIVE_RIGHT,
    RELATIVE_BACK

} MazeRelativeDirection;


// ==========================================
// EXIT INFORMATION
// ==========================================

typedef enum {

    EXIT_UNKNOWN = 0,
    EXIT_BLOCKED = 1,
    EXIT_OPEN    = 2

} MazeExitState;


// ==========================================
// MAZE NODE
// ==========================================

typedef struct {

    bool active;

    uint16_t id;

    // Estimated global position
    double x_mm;
    double y_mm;

    // Number of visits
    uint32_t visitCount;

    // Number of position measurements
    uint32_t positionSamples;

    // Information about four exits
    MazeExitState exitState[4];

    // Edge index for each absolute direction
    // -1 means no connection recorded
    int16_t edgeByDirection[4];

    // Exact recorded physical outgoing heading (odom radians) for each exit slot
    // Supports arbitrary non-90° Y-junctions, 45° diagonals, and curved corridors!
    double exitHeading_rad[4];
    bool hasExitHeading[4];

} MazeNode;


// ==========================================
// MAZE EDGE
// ==========================================

typedef struct {

    bool active;

    uint16_t id;

    uint16_t fromNode;
    uint16_t toNode;

    MazeDirection fromDirection;
    MazeDirection toDirection;

    // Physical path length
    double length_mm;

    // Number of times this edge was traversed
    uint32_t traversalCount;

    // Number of length measurements
    uint32_t lengthSamples;

} MazeEdge;


// ==========================================
// COMPLETE MAZE MAP
// ==========================================

typedef struct {

    MazeNode nodes[MAX_MAZE_NODES];

    MazeEdge edges[MAX_MAZE_EDGES];

    uint16_t nodeCount;
    uint16_t edgeCount;

} MazeMap;


// ==========================================
// INITIALIZATION
// ==========================================

void maze_mapper_init(MazeMap *map);


// ==========================================
// NODE MANAGEMENT
// ==========================================

bool maze_mapper_find_node(
    const MazeMap *map,
    double x_mm,
    double y_mm,
    double tolerance_mm,
    uint16_t *nodeId
);


bool maze_mapper_add_or_get_node(
    MazeMap *map,
    double x_mm,
    double y_mm,
    double tolerance_mm,
    uint16_t *nodeId,
    bool *created
);


bool maze_mapper_set_exit_state(
    MazeMap *map,
    uint16_t nodeId,
    MazeDirection direction,
    MazeExitState state
);

bool maze_mapper_set_exit_heading(
    MazeMap *map,
    uint16_t nodeId,
    MazeDirection direction,
    double heading_rad
);


// ==========================================
// DIRECTION CONVERSION
// ==========================================

MazeDirection maze_mapper_relative_to_absolute(
    MazeDirection heading,
    MazeRelativeDirection relative
);


// ==========================================
// EDGE MANAGEMENT
// ==========================================

bool maze_mapper_record_edge(
    MazeMap *map,
    uint16_t fromNode,
    MazeDirection fromDirection,
    uint16_t toNode,
    MazeDirection toDirection,
    double length_mm,
    uint16_t *edgeId
);


bool maze_mapper_mark_edge_traversed(
    MazeMap *map,
    uint16_t edgeId
);


// ==========================================
// DATA ACCESS
// ==========================================

const MazeNode *maze_mapper_get_node(
    const MazeMap *map,
    uint16_t nodeId
);


const MazeEdge *maze_mapper_get_edge(
    const MazeMap *map,
    uint16_t edgeId
);


#endif
