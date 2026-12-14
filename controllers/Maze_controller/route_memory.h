
#ifndef ROUTE_MEMORY_H
#define ROUTE_MEMORY_H

#include <stdbool.h>
#include <stdint.h>

#include "path_planner.h"


// ==========================================
// STORED MOVEMENT
// ==========================================

typedef struct {

    uint16_t from_node;
    uint16_t to_node;

    uint16_t edge_id;

    // Direction used when entering the edge
    MazeDirection departure_direction;

    // Direction to use when returning
    MazeDirection reverse_direction;

    double length_mm;

} RouteMemoryEntry;


// ==========================================
// ROUTE MEMORY STACK
// ==========================================

typedef struct {

    bool initialized;

    uint16_t root_node;

    uint16_t current_node;

    uint16_t count;

    // Current reduced path from root to robot
    RouteMemoryEntry entries[MAX_PATH_STEPS];

} RouteMemory;


// ==========================================
// INITIALIZATION
// ==========================================

bool route_memory_init(
    RouteMemory *memory,
    uint16_t rootNode
);


// ==========================================
// RECORD COMPLETED MOVEMENT
// ==========================================

bool route_memory_record_transition(
    RouteMemory *memory,
    const MazeMap *map,
    uint16_t fromNode,
    uint16_t toNode,
    uint16_t edgeId
);


// ==========================================
// BUILD RETURN ROUTE
// ==========================================

bool route_memory_build_return_plan(
    const RouteMemory *memory,
    MazeDirection currentHeading,
    PathPlan *plan
);


// ==========================================
// MEMORY ACCESS
// ==========================================

uint16_t route_memory_get_count(
    const RouteMemory *memory
);

uint16_t route_memory_get_current_node(
    const RouteMemory *memory
);


// ==========================================
// RESET
// ==========================================

void route_memory_reset(
    RouteMemory *memory
);


#endif
