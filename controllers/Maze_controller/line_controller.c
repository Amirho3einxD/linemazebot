#include "line_controller.h"
#include "config.h"

#include <math.h>
#include <string.h>
#include <stddef.h>


// ==========================================
// LIMIT VALUE
// ==========================================

static double clamp_value(
    double value,
    double minimum,
    double maximum
) {

    if (value < minimum)
        return minimum;

    if (value > maximum)
        return maximum;

    return value;
}


// ==========================================
// CHECK LINE ESTIMATE
// ==========================================

static bool estimate_is_usable(
    const LineEstimate *estimate
) {

    if (estimate == NULL)
        return false;

    return
        estimate->valid &&
        !estimate->ambiguous &&
        isfinite(estimate->position_mm);
}


// ==========================================
// INITIALIZE & CONFIGURE CONTROLLER
// ==========================================

void line_controller_init(
    LineController *controller
) {

    if (controller == NULL)
        return;

    memset(controller, 0, sizeof(*controller));
    controller->previous_source_row = -1;
    controller->allow_rear_fallback = false;
}


void line_controller_set_rear_fallback(
    LineController *controller,
    bool allowRear
) {

    if (controller == NULL)
        return;

    controller->allow_rear_fallback = allowRear;
}


void line_controller_set_speed(
    LineController *controller,
    double speed_m_s
) {

    if (controller == NULL)
        return;

    controller->current_speed_m_s = fmax(0.0, speed_m_s);
}


// ==========================================
// RESET CONTROLLER
// ==========================================

void line_controller_reset(
    LineController *controller
) {

    if (controller == NULL)
        return;

    controller->initialized = false;
    controller->previous_error_mm = 0.0;
    controller->filtered_derivative_mm_s = 0.0;
    controller->previous_source_row = -1;
}


// ==========================================
// MAIN 3-ROW FUSED LINE CONTROL
// ==========================================

bool line_controller_update(
    LineController *controller,
    const LineEstimateSet *estimates,
    double dt_seconds,
    LineControlCommand *command
) {

    if (
        controller == NULL ||
        estimates == NULL ||
        command == NULL ||
        !isfinite(dt_seconds) ||
        dt_seconds <= 0.0
    ) {
        return false;
    }

    memset(command, 0, sizeof(*command));

    bool frontUsable = estimate_is_usable(&estimates->rows[ROW_FRONT]);
    bool middleUsable = estimate_is_usable(&estimates->rows[ROW_MIDDLE]);
    bool rearUsable =
        controller->allow_rear_fallback &&
        estimate_is_usable(&estimates->rows[ROW_REAR]);

    // ======================================
    // SELECT PRIMARY LINE SOURCE
    // ======================================

    int sourceRow = -1;
    double error = 0.0;

    if (middleUsable) {
        sourceRow = ROW_MIDDLE;
        error = estimates->rows[ROW_MIDDLE].position_mm;

        // Blend middle + front slightly for sub-millimeter centroid smoothness
        if (
            frontUsable &&
            fabs(estimates->rows[ROW_FRONT].position_mm - error) <= 12.0
        ) {
            error = 0.65 * error + 0.35 * estimates->rows[ROW_FRONT].position_mm;
        }
    } else if (frontUsable) {
        sourceRow = ROW_FRONT;
        error = estimates->rows[ROW_FRONT].position_mm;
    } else if (rearUsable) {
        sourceRow = ROW_REAR;
        error = estimates->rows[ROW_REAR].position_mm;
    }

    if (sourceRow < 0) {
        line_controller_reset(controller);
        return false;
    }

    command->lateral_error_mm = error;
    command->used_fallback = (sourceRow != ROW_MIDDLE);

    // ======================================
    // GEOMETRIC HEADING PREVIEW ACROSS ROWS
    // ======================================

    double preview = 0.0;

    if (
        frontUsable &&
        rearUsable &&
        fabs(estimates->rows[ROW_FRONT].position_mm -
             estimates->rows[ROW_REAR].position_mm) <= 25.0
    ) {
        // 20 mm baseline (front - rear): noise-free heading angle indicator
        preview =
            estimates->rows[ROW_FRONT].position_mm -
            estimates->rows[ROW_REAR].position_mm;
    } else if (
        frontUsable &&
        middleUsable &&
        fabs(estimates->rows[ROW_FRONT].position_mm -
             estimates->rows[ROW_MIDDLE].position_mm) <= 20.0
    ) {
        // Scale 10 mm baseline (front - middle) to match 20 mm baseline
        preview =
            2.0 * (estimates->rows[ROW_FRONT].position_mm -
                   estimates->rows[ROW_MIDDLE].position_mm);
    } else if (
        middleUsable &&
        rearUsable &&
        fabs(estimates->rows[ROW_MIDDLE].position_mm -
             estimates->rows[ROW_REAR].position_mm) <= 20.0
    ) {
        preview =
            2.0 * (estimates->rows[ROW_MIDDLE].position_mm -
                   estimates->rows[ROW_REAR].position_mm);
    }

    command->preview_error_mm = preview;

    // ======================================
    // DT-INVARIANT FILTERED DERIVATIVE
    // ======================================

    bool sourceChanged = (controller->previous_source_row != sourceRow);

    if (!controller->initialized || sourceChanged) {
        controller->previous_error_mm = error;
        controller->filtered_derivative_mm_s = 0.0;
        controller->initialized = true;
    }

    double rawDerivative = (error - controller->previous_error_mm) / dt_seconds;
    double alpha = dt_seconds / (LINE_DERIVATIVE_FILTER_TAU_S + dt_seconds);
    alpha = clamp_value(alpha, 0.0, 1.0);

    if (sourceChanged) {
        controller->filtered_derivative_mm_s = 0.0;
    } else {
        controller->filtered_derivative_mm_s =
            alpha * rawDerivative +
            (1.0 - alpha) * controller->filtered_derivative_mm_s;
    }

    // ======================================
    // PD + GEOMETRIC PREVIEW CONTROL
    // ======================================

    // Speed-dependent KP: higher speed needs higher gain to keep the robot
    // centered on the line. Below LINE_KP_SPEED_THRESHOLD_M_S use base KP;
    // above it, interpolate toward LINE_KP_HIGH_SPEED.
    double kp = LINE_KP;
    if (controller->current_speed_m_s > LINE_KP_SPEED_THRESHOLD_M_S) {
        double t = clamp_value(
            (controller->current_speed_m_s - LINE_KP_SPEED_THRESHOLD_M_S) /
            (MOTION_SPEED_RUN_CRUISE_M_S - LINE_KP_SPEED_THRESHOLD_M_S),
            0.0,
            1.0
        );
        kp = LINE_KP + t * (LINE_KP_HIGH_SPEED - LINE_KP);
    }

    double proportional = kp * error;
    double derivative = LINE_KD * controller->filtered_derivative_mm_s;
    double previewCorrection = LINE_PREVIEW_GAIN * preview;

    double angularVelocity = proportional + derivative + previewCorrection;

    angularVelocity = clamp_value(
        angularVelocity,
        -LINE_MAX_ANGULAR_VELOCITY,
        LINE_MAX_ANGULAR_VELOCITY
    );

    controller->previous_error_mm = error;
    controller->previous_source_row = sourceRow;

    command->derivative_mm_s = controller->filtered_derivative_mm_s;
    command->angular_velocity_rad_s = angularVelocity;
    command->valid = true;

    return true;
}
