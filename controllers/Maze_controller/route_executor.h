#ifndef ROUTE_EXECUTOR_H
#define ROUTE_EXECUTOR_H

#include <stdbool.h>

#include "maze_solver.h"
#include "turn_controller.h"
#include "motion_planner.h"
#include "motor_control.h"
#include "robot_devices.h"
#include "line_estimator.h"
#include "line_controller.h"


// ==========================================
// ROUTE EXECUTION STATES
// ==========================================

typedef enum {

    ROUTE_STATE_IDLE,

    ROUTE_STATE_TURNING,

    ROUTE_STATE_FOLLOWING_EDGE,

    ROUTE_STATE_ARRIVED,

    ROUTE_STATE_WAITING_FOR_MAP,

    ROUTE_STATE_COMPLETE,

    ROUTE_STATE_FAILED

} RouteExecutionState;


// ==========================================
// ROUTE EXECUTION OUTPUT
// ==========================================

typedef struct {

    RouteExecutionState state;

    MotorWheelCommand wheels;

    // New edge arrival event
    bool edge_arrived;

    // Entire route completed
    bool route_complete;

    // Requires more map information
    bool waiting_for_map;

    // Execution failure
    bool failed;

    // Current line tracking availability
    bool line_tracking;

    double target_linear_velocity_m_s;
    double target_angular_velocity_rad_s;

} RouteExecutionOutput;


// ==========================================
// ROUTE EXECUTOR STATE
// ==========================================

typedef struct {

    bool initialized;

    RouteExecutionState state;

    // Current navigation decision
    MazeSolverDecision activeDecision;

    // Own motion and turn controllers
    MotionPlanner motionPlanner;

    TurnController turnController;

} RouteExecutor;


// ==========================================
// INITIALIZATION & CONFIG
// ==========================================

void route_executor_init(
    RouteExecutor *executor
);

void route_executor_set_cruise_speed(
    RouteExecutor *executor,
    double cruiseSpeed_m_s
);


// ==========================================
// MARK EDGE ARRIVED WITHOUT HARSH STOP
// ==========================================

bool route_executor_mark_arrived(
    RouteExecutor *executor
);


// ==========================================
// START A NEW MOVEMENT
// ==========================================

bool route_executor_start(
    RouteExecutor *executor,
    const MazeSolverDecision *decision
);

bool route_executor_start_with_heading(
    RouteExecutor *executor,
    const MazeSolverDecision *decision,
    double currentHeading_rad
);

bool route_executor_start_turn_arc(
    RouteExecutor *executor,
    const MazeSolverDecision *decision,
    double currentHeading_rad,
    double turnRadius_mm
);

bool route_executor_start_exact_turn(
    RouteExecutor *executor,
    const MazeSolverDecision *decision,
    TurnDirection turnDirection,
    double targetAngle_rad
);


// ==========================================
// UPDATE ROUTE EXECUTION
// ==========================================

bool route_executor_update(
    RouteExecutor *executor,
    const RobotDevices *devices,
    const LineEstimateSet *lineEstimates,
    const LineControlCommand *lineCommand,
    bool nextNodeConfirmed,
    double dt_seconds,
    RouteExecutionOutput *output
);


// ==========================================
// RESET
// ==========================================

void route_executor_reset(
    RouteExecutor *executor
);


#endif
