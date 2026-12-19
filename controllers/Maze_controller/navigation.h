#ifndef NAVIGATION_H
#define NAVIGATION_H

#include <stdbool.h>
#include <stdint.h>

#include "maze_solver.h"
#include "path_planner.h"
#include "odometry.h"


// ==========================================
// NAVIGATION MODE
// ==========================================

typedef enum {

    NAV_MODE_DFS_EXPLORATION,

    NAV_MODE_TREMAUX_EXPLORATION,

    NAV_MODE_SPEED_RUN

} NavigationMode;


// ==========================================
// NAVIGATION STATUS
// ==========================================

typedef enum {

    NAV_STATUS_WAITING_FOR_NODE,

    NAV_STATUS_DECISION_READY,

    NAV_STATUS_GOAL_REACHED,

    NAV_STATUS_COMPLETE,

    NAV_STATUS_MAP_INCOMPLETE,

    NAV_STATUS_ERROR

} NavigationStatus;


// ==========================================
// NAVIGATION INPUT
// ==========================================

typedef struct {

    // One event when a node is confirmed
    bool node_confirmed;

    // Current global position (wheel axle at node center)
    double x_mm;
    double y_mm;

    // Cardinal heading at the node
    MazeDirection heading;

    // Known exit states in absolute directions
    MazeExitState exits[4];

    // Distance since previous confirmed node
    double distance_from_previous_mm;

    // Goal detection supplied by sensor analysis
    bool goal_detected;

} NavigationObservation;


// ==========================================
// NAVIGATION OUTPUT
// ==========================================

typedef struct {

    bool valid;

    NavigationStatus status;

    // Current map node
    uint16_t current_node;

    bool new_node_created;

    bool goal_noted;

    // Decision from DFS, Tremaux or path planner
    MazeSolverDecision decision;

} NavigationOutput;


// ==========================================
// COMPLETE NAVIGATION STATE
// ==========================================

typedef struct {

    bool initialized;

    NavigationMode mode;

    // Complete maze memory
    MazeMap map;

    // Exploration strategies
    MazeDfsSolver dfs;
    MazeTremauxSolver tremaux;

    // Optimized route
    PathPlan speed_route;

    // Current position in maze graph
    uint16_t root_node;
    uint16_t current_node;
    MazeDirection current_heading;

    bool has_current_node;
    bool root_is_virtual;

    // Goal tracking during exploration
    bool goal_found;
    uint16_t goal_node;
    bool continue_exploration_after_goal;

    // Previous movement information
    bool pending_traversal;
    uint16_t pending_from_node;
    MazeDirection pending_departure_direction;
    double pending_distance_mm;

    // Speed-run progress
    uint16_t route_step_index;

} Navigation;


// ==========================================
// INITIALIZATION
// ==========================================

bool navigation_init(
    Navigation *navigation,
    NavigationMode mode,
    double startX_mm,
    double startY_mm,
    MazeDirection startHeading
);


// ==========================================
// MAIN NAVIGATION UPDATE
// ==========================================

bool navigation_update(
    Navigation *navigation,
    const NavigationObservation *observation,
    NavigationOutput *output
);


// ==========================================
// OPTIMIZED ROUTE & SPEED-RUN LAUNCH
// ==========================================

bool navigation_plan_speed_run(
    Navigation *navigation,
    uint16_t goalNode,
    PathCostMode costMode
);

bool navigation_get_next_speed_run_decision(
    Navigation *navigation,
    NavigationOutput *output
);


// ==========================================
// ACCESS MAP AND ROUTE
// ==========================================

const MazeMap *navigation_get_map(
    const Navigation *navigation
);

const PathPlan *navigation_get_route(
    const Navigation *navigation
);


// ==========================================
// CONVERT ODOMETRY HEADING TO CARDINAL
// ==========================================

bool navigation_heading_from_odom(
    double heading_rad,
    MazeDirection *direction
);

double navigation_cardinal_to_odom_rad(
    MazeDirection direction
);


#endif
