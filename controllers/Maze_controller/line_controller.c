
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
// INITIALIZE CONTROLLER
// ==========================================

void line_controller_init(
    LineController *controller
) {

    if (controller == NULL)
        return;

    memset(
        controller,
        0,
        sizeof(*controller)
    );

    controller->previous_source_row = -1;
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
// MAIN LINE CONTROL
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


    memset(
        command,
        0,
        sizeof(*command)
    );


    // ======================================
    // SELECT LINE SOURCE
    // ======================================

    int sourceRow = -1;

    const LineEstimate *selectedLine = NULL;


    // Middle row has the highest priority

    if (
        estimate_is_usable(
            &estimates->rows[ROW_MIDDLE]
        )
    ) {

        sourceRow = ROW_MIDDLE;

    }

    // Front row is the first fallback

    else if (
        estimate_is_usable(
            &estimates->rows[ROW_FRONT]
        )
    ) {

        sourceRow = ROW_FRONT;

    }

    // The rear row is mechanically saturated in this robot model and is
    // diagnostic-only.  Never use it as a control fallback.


    // ======================================
    // NO RELIABLE LINE
    // ======================================

    if (sourceRow < 0) {

        line_controller_reset(controller);

        return false;
    }


    selectedLine = &estimates->rows[sourceRow];


    // ======================================
    // LATERAL ERROR
    // ======================================

    double error =
        selectedLine->position_mm;


    command->lateral_error_mm = error;

    command->used_fallback =
        sourceRow != ROW_MIDDLE;


    // ======================================
    // FRONT PREVIEW
    // ======================================

    double preview = 0.0;

    bool frontUsable =
        estimate_is_usable(
            &estimates->rows[ROW_FRONT]
        );

    bool middleUsable =
        estimate_is_usable(
            &estimates->rows[ROW_MIDDLE]
        );


    if (
        sourceRow == ROW_MIDDLE &&
        frontUsable &&
        middleUsable &&
        fabs(estimates->rows[ROW_FRONT].position_mm -
             estimates->rows[ROW_MIDDLE].position_mm) <= 20.0
    ) {

        preview =
            estimates->rows[ROW_FRONT].position_mm -
            estimates->rows[ROW_MIDDLE].position_mm;
    }


    command->preview_error_mm = preview;


    // ======================================
    // RESET DERIVATIVE ON SOURCE CHANGE
    // ======================================

    bool sourceChanged =
        controller->previous_source_row != sourceRow;


    if (
        !controller->initialized ||
        sourceChanged
    ) {

        controller->previous_error_mm = error;

        controller->filtered_derivative_mm_s = 0.0;

        controller->initialized = true;
    }


    // ======================================
    // ERROR DERIVATIVE
    // ======================================

    double rawDerivative =
        (
            error -
            controller->previous_error_mm
        ) / dt_seconds;


    // ======================================
    // FILTER DERIVATIVE
    // ======================================

    double alpha =
        clamp_value(
            LINE_DERIVATIVE_FILTER_ALPHA,
            0.0,
            1.0
        );


    if (sourceChanged) {

        controller->filtered_derivative_mm_s = 0.0;

    } else {

        controller->filtered_derivative_mm_s =
            alpha * rawDerivative +
            (1.0 - alpha) *
            controller->filtered_derivative_mm_s;
    }


    // ======================================
    // PD + PREVIEW CONTROL
    // ======================================

    double proportional =
        LINE_KP * error;

    double derivative =
        LINE_KD *
        controller->filtered_derivative_mm_s;

    double previewCorrection =
        LINE_PREVIEW_GAIN * preview;


    double angularVelocity =
        proportional +
        derivative +
        previewCorrection;


    // ======================================
    // LIMIT ANGULAR VELOCITY
    // ======================================

    angularVelocity = clamp_value(
        angularVelocity,
        -LINE_MAX_ANGULAR_VELOCITY,
        LINE_MAX_ANGULAR_VELOCITY
    );


    // ======================================
    // UPDATE INTERNAL STATE
    // ======================================

    controller->previous_error_mm = error;

    controller->previous_source_row = sourceRow;


    // ======================================
    // OUTPUT
    // ======================================

    command->derivative_mm_s =
        controller->filtered_derivative_mm_s;

    command->angular_velocity_rad_s =
        angularVelocity;

    command->valid = true;


    return true;
}
