
#ifndef TURN_CONTROLLER_H
#define TURN_CONTROLLER_H

#include <stdbool.h>

#include "robot_devices.h"
#include "line_controller.h"
#include "motor_control.h"


// ==========================================
// TURN DIRECTION
// ==========================================

// Positive = LEFT
// Negative = RIGHT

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

    // Requested rotation angle
    double target_angle_rad;

    // Starting encoder readings for pivot
    double pivot_start_left;
    double pivot_start_right;

    // Starting encoder readings for acquisition
    double acquire_start_left;
    double acquire_start_right;

    int acquire_search_direction;

    // Time tracking
    double total_elapsed_s;
    double state_elapsed_s;

    // Rotation information
    double completed_angle_rad;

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
// START TURN
// ==========================================

bool turn_controller_start(
    TurnController *controller,
    TurnDirection direction,
    double targetAngle_rad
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
