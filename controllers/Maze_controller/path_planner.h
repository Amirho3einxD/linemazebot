
#ifndef PATH_PLANNER_H
#define PATH_PLANNER_H

#include <stdbool.h>
#include <stdint.h>

#include "maze_mapper.h"
#include "config.h"


// ==========================================
// PATH OPTIMIZATION MODE
// ==========================================

typedef enum {

    // Minimize total traveled distance
    PATH_COST_SHORTEST_DISTANCE,

    // Minimize estimated total travel time
    PATH_COST_FASTEST_TIME

} PathCostMode;


// ==========================================
// SINGLE PATH STEP
// ==========================================

typedef struct {

    uint16_t from_node;
    uint16_t to_node;

    uint16_t edge_id;

    // Absolute direction from current node
    MazeDirection direction;

    // Direction relative to robot heading
    MazeRelativeDirection relative_direction;

    double distance_mm;

    double estimated_time_s;

} PathStep;


// ==========================================
// COMPLETE PATH PLAN
// ==========================================

typedef struct {

    bool valid;

    PathCostMode mode;

    uint16_t start_node;
    uint16_t goal_node;

    uint16_t step_count;

    double total_distance_mm;

    double estimated_time_s;

    double optimization_cost;

    PathStep steps[MAX_PATH_STEPS];

} PathPlan;


// ==========================================
// FIND OPTIMAL ROUTE
// ==========================================

bool path_planner_find_route(
    const MazeMap *map,
    uint16_t startNode,
    MazeDirection startHeading,
    uint16_t goalNode,
    PathCostMode mode,
    PathPlan *plan
);


#endif
