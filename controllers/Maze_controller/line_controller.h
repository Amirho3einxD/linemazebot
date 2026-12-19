#ifndef LINE_CONTROLLER_H
#define LINE_CONTROLLER_H

#include <stdbool.h>

#include "line_estimator.h"


// ==========================================
// LINE CONTROLLER INTERNAL STATE
// ==========================================

typedef struct {

    bool initialized;

    // Previous lateral error
    double previous_error_mm;

    // Filtered error derivative
    double filtered_derivative_mm_s;

    int previous_source_row;

    // Current linear speed (m/s) for speed-dependent gain scaling
    double current_speed_m_s;

    // Allow rear CNY70 row as third fallback once outside green start circle
    bool allow_rear_fallback;

} LineController;


// ==========================================
// LINE CONTROL OUTPUT
// ==========================================

typedef struct {

    bool valid;

    // Estimated lateral line position (mm; +left, -right)
    double lateral_error_mm;

    // Geometric heading preview across sensor rows (mm)
    double preview_error_mm;

    // Filtered derivative (mm/s)
    double derivative_mm_s;

    // Positive = turn left, Negative = turn right
    double angular_velocity_rad_s;

    // Optional explicit linear speed cap (<= 0 means use planner default)
    double speed_limit_m_s;

    // True when front or rear row was used instead of middle row
    bool used_fallback;

    bool recovery_mode;
    bool recovery_reverse;

} LineControlCommand;


// ==========================================
// INITIALIZATION & CONFIG
// ==========================================

void line_controller_init(
    LineController *controller
);

void line_controller_set_rear_fallback(
    LineController *controller,
    bool allowRear
);

void line_controller_set_speed(
    LineController *controller,
    double speed_m_s
);


// ==========================================
// RESET
// ==========================================

void line_controller_reset(
    LineController *controller
);


// ==========================================
// MAIN LINE CONTROL
// ==========================================

bool line_controller_update(
    LineController *controller,
    const LineEstimateSet *estimates,
    double dt_seconds,
    LineControlCommand *command
);


#endif
