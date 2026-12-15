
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

} LineController;


// ==========================================
// LINE CONTROL OUTPUT
// ==========================================

typedef struct {

    bool valid;

    // Estimated lateral line position
    double lateral_error_mm;

    // Front-to-middle position difference
    double preview_error_mm;

    // Filtered derivative
    double derivative_mm_s;

    // Positive = turn left
    // Negative = turn right
    double angular_velocity_rad_s;

    // True when front or rear row was used
    // instead of the middle row
    bool used_fallback;

    bool recovery_mode;

    // Optional direct linear-speed target used by bounded maneuvers such as
    // junction centering, where speed is planned from remaining distance.
    bool speed_override;
    double target_linear_velocity_m_s;

    // Recovery crawls forward while the middle row sees a candidate line,
    // and reverses while searching without a middle-row detection.
    bool recovery_reverse;

} LineControlCommand;


// ==========================================
// INITIALIZATION
// ==========================================

void line_controller_init(
    LineController *controller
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
