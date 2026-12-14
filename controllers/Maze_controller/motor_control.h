
#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdbool.h>

#include "motion_planner.h"
#include "robot_devices.h"


// ==========================================
// WHEEL COMMAND
// ==========================================

typedef struct {

    // Wheel angular velocity in rad/s
    double left_wheel_rad_s;

    double right_wheel_rad_s;

    // True if speed was limited
    bool saturated;

} MotorWheelCommand;


// ==========================================
// CALCULATE WHEEL SPEEDS
// ==========================================

bool motor_control_calculate(
    const MotionCommand *motion,
    MotorWheelCommand *wheelCommand
);


// ==========================================
// APPLY WHEEL COMMAND
// ==========================================

bool motor_control_apply(
    const RobotDevices *devices,
    const MotorWheelCommand *wheelCommand
);


// ==========================================
// COMPLETE MOTOR UPDATE
// ==========================================

bool motor_control_update(
    const RobotDevices *devices,
    const MotionCommand *motion,
    MotorWheelCommand *wheelCommand
);


#endif
