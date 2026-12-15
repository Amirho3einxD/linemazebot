
#include "motion_planner.h"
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
// MOVE TOWARD TARGET
// ==========================================

static double move_toward(
    double current,
    double target,
    double maximumChange
) {

    double difference = target - current;

    if (difference > maximumChange)
        return current + maximumChange;

    if (difference < -maximumChange)
        return current - maximumChange;

    return target;
}


// ==========================================
// INITIALIZE
// ==========================================

void motion_planner_init(
    MotionPlanner *planner
) {

    if (planner == NULL)
        return;

    memset(
        planner,
        0,
        sizeof(*planner)
    );

    planner->initialized = true;
}


// ==========================================
// RESET
// ==========================================

void motion_planner_reset(
    MotionPlanner *planner
) {

    if (planner == NULL)
        return;

    planner->current_linear_velocity_m_s = 0.0;

    planner->current_angular_velocity_rad_s = 0.0;

    planner->initialized = true;
}


// ==========================================
// MOTION PLANNING
// ==========================================

bool motion_planner_update(
    MotionPlanner *planner,
    const LineControlCommand *lineCommand,
    double dt_seconds,
    MotionCommand *command
) {

    if (
        planner == NULL ||
        lineCommand == NULL ||
        command == NULL ||
        !isfinite(dt_seconds) ||
        dt_seconds <= 0.0
    ) {

        return false;
    }


    if (!planner->initialized)
        motion_planner_init(planner);


    memset(command, 0, sizeof(*command));


    // ======================================
    // DETERMINE TARGET VELOCITIES
    // ======================================

    double targetLinearVelocity = 0.0;

    double targetAngularVelocity = 0.0;


    command->line_tracking =
        lineCommand->valid;


    if (lineCommand->valid) {

        if (
            !isfinite(lineCommand->lateral_error_mm) ||
            !isfinite(lineCommand->angular_velocity_rad_s)
        ) {
            return false;
        }


        // ----------------------------------
        // Initial cruise speed
        // ----------------------------------

        if (lineCommand->speed_override) {
            if (!isfinite(lineCommand->target_linear_velocity_m_s))
                return false;
            targetLinearVelocity = clamp_value(
                lineCommand->target_linear_velocity_m_s,
                -MOTION_CRUISE_SPEED_M_S,
                MOTION_CRUISE_SPEED_M_S);
        } else {
            targetLinearVelocity =
                lineCommand->recovery_mode
                    ? (lineCommand->recovery_reverse
                           ? -TURN_ACQUIRE_SPEED_M_S
                           : TURN_ACQUIRE_SPEED_M_S)
                    : MOTION_CRUISE_SPEED_M_S;
        }


        // ----------------------------------
        // Reduce speed according to deviation
        // ----------------------------------

        double deviationFactor =
            clamp_value(
                fabs(lineCommand->lateral_error_mm) /
                MOTION_ERROR_FULL_SCALE_MM,
                0.0,
                1.0
            );


        double speedFactor =
            1.0 -
            MOTION_ERROR_SPEED_REDUCTION *
            deviationFactor;


        if (!lineCommand->speed_override)
            targetLinearVelocity *= speedFactor;


        // ----------------------------------
        // Apply minimum normal speed
        // ----------------------------------

        if (
            !lineCommand->recovery_mode &&
            !lineCommand->speed_override &&
            targetLinearVelocity <
            MOTION_MIN_SPEED_M_S
        ) {

            targetLinearVelocity =
                MOTION_MIN_SPEED_M_S;
        }


        // ----------------------------------
        // Apply lateral acceleration limit
        // ----------------------------------

        targetAngularVelocity =
            clamp_value(
                lineCommand->angular_velocity_rad_s,
                -LINE_MAX_ANGULAR_VELOCITY,
                LINE_MAX_ANGULAR_VELOCITY
            );


        double angularMagnitude =
            fabs(targetAngularVelocity);


        if (angularMagnitude > 0.001) {

            double curveSpeedLimit =
                MOTION_MAX_LATERAL_ACCEL_M_S2 /
                angularMagnitude;


            if (
                targetLinearVelocity >
                curveSpeedLimit
            ) {

                targetLinearVelocity =
                    curveSpeedLimit;
            }
        }
    }


    // ======================================
    // APPLY LINEAR ACCELERATION LIMIT
    // ======================================

    double linearRate =
        targetLinearVelocity <
        planner->current_linear_velocity_m_s
        ? MOTION_MAX_DECEL_M_S2
        : MOTION_MAX_ACCEL_M_S2;


    planner->current_linear_velocity_m_s =
        move_toward(
            planner->current_linear_velocity_m_s,
            targetLinearVelocity,
            linearRate * dt_seconds
        );


    // ======================================
    // APPLY ANGULAR ACCELERATION LIMIT
    // ======================================

    planner->current_angular_velocity_rad_s =
        move_toward(
            planner->current_angular_velocity_rad_s,
            targetAngularVelocity,
            MOTION_MAX_ANGULAR_ACCEL_RAD_S2 *
            dt_seconds
        );


    // ======================================
    // FINAL OUTPUT
    // ======================================

    command->linear_velocity_m_s =
        planner->current_linear_velocity_m_s;

    command->angular_velocity_rad_s =
        planner->current_angular_velocity_rad_s;

    command->valid = true;


    return true;
}
