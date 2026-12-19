#ifndef TURN_CONTROLLER_H
#define TURN_CONTROLLER_H

#include <stdbool.h>

#include "robot_devices.h"
#include "line_controller.h"
#include "motor_control.h"


// ==========================================
// TURN DIRECTION
// ==========================================

// Positive = LEFT (CCW)
// Negative = RIGHT (CW)

typedef enum {

    TURN_DIRECTION_RIGHT = -1,
    TURN_DIRECTION_LEFT = 1

} TurnDirection;


// ==========================================
// TURN STATE MACHINE
// ==========================================

typedef enum {

    TURN_STATE_IDLE,

    TURN_STATE_BRAKING,

    TURN_STATE_PIVOTING,

    TURN_STATE_ACQUIRING_LINE,

    TURN_STATE_COMPLETE,

    TURN_STATE_FAILED

} TurnState;


// ==========================================
// TURN CONTROLLER STATE
// ==========================================

typedef struct {

    TurnState state;

    TurnDirection direction;

    // Requested rotation angle (positive, radians)
    double target_angle_rad;

    // Turn radius (0.0 = in-place pivot, >0 = smooth forward arc turn in mm)
    double turn_radius_mm;

    // Starting encoder readings for pivot/arc (encoder fallback)
    double pivot_start_left;
    double pivot_start_right;
    bool pivot_origin_captured;

    // Anti-lock controlled braking state and rest-velocity detection
    double brake_linear_velocity_m_s;
    double brake_zero_elapsed_s;
    double brake_prev_left;
    double brake_prev_right;
    bool brake_prev_valid;

    // Trapezoidal pivot angular speed state (rad/s)
    double current_pivot_angular_rad_s;

    // Time tracking
    double total_elapsed_s;
    double state_elapsed_s;

    // Rotation progress (positive along requested direction)
    double completed_angle_rad;
    double gyro_integrated_angle_rad;
    bool using_imu;

    // Line acquisition
    double acquire_distance_mm;
    int centered_frames;
    bool failure_reported;
    double diagnostic_elapsed_s;

    bool initialized;

} TurnController;


// ==========================================
// TURN OUTPUT
// ==========================================

typedef struct {

    TurnState state;

    MotorWheelCommand wheels;

    double completed_angle_rad;

    double remaining_angle_rad;

    double acquire_distance_mm;

    bool active;
    bool completed;
    bool failed;

} TurnOutput;


// ==========================================
// INITIALIZATION
// ==========================================

void turn_controller_init(
    TurnController *controller
);


// ==========================================
// START IN-PLACE PIVOT OR SMOOTH ARC TURN
// ==========================================

bool turn_controller_start(
    TurnController *controller,
    TurnDirection direction,
    double targetAngle_rad
);

bool turn_controller_start_arc(
    TurnController *controller,
    TurnDirection direction,
    double targetAngle_rad,
    double turnRadius_mm
);

void turn_controller_set_entry_speed(
    TurnController *controller,
    double entryLinearVelocity_m_s
);


// ==========================================
// UPDATE TURN
// ==========================================

bool turn_controller_update(
    TurnController *controller,
    const RobotDevices *devices,
    const LineEstimateSet *lineEstimates,
    const LineControlCommand *lineCommand,
    double dt_seconds,
    TurnOutput *output
);


// ==========================================
// RESET
// ==========================================

void turn_controller_reset(
    TurnController *controller
);


#endif
