
#ifndef MOTION_PLANNER_H
#define MOTION_PLANNER_H

#include <stdbool.h>

#include "line_controller.h"


// ==========================================
// MOTION PLANNER STATE
// ==========================================

typedef struct {

    bool initialized;

    // Current commanded linear velocity
    double current_linear_velocity_m_s;

    // Current commanded angular velocity
    double current_angular_velocity_rad_s;

} MotionPlanner;


// ==========================================
// MOTION COMMAND
// ==========================================

typedef struct {

    bool valid;

    // Whether line tracking is currently available
    bool line_tracking;

    // Robot linear velocity (m/s)
    double linear_velocity_m_s;

    // Robot angular velocity (rad/s)
    double angular_velocity_rad_s;

} MotionCommand;


// ==========================================
// INITIALIZATION
// ==========================================

void motion_planner_init(
    MotionPlanner *planner
);


// ==========================================
// RESET
// ==========================================

void motion_planner_reset(
    MotionPlanner *planner
);


// ==========================================
// GENERATE MOTION COMMAND
// ==========================================

bool motion_planner_update(
    MotionPlanner *planner,
    const LineControlCommand *lineCommand,
    double dt_seconds,
    MotionCommand *command
);


#endif
