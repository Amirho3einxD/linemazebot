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

    memset(planner, 0, sizeof(*planner));
    planner->cruise_speed_m_s = MOTION_CRUISE_SPEED_M_S;
    planner->initialized = true;
}


// ==========================================
// SET CRUISE SPEED
// ==========================================

void motion_planner_set_cruise_speed(
    MotionPlanner *planner,
    double cruiseSpeed_m_s
) {

    if (
        planner == NULL ||
        !isfinite(cruiseSpeed_m_s) ||
        cruiseSpeed_m_s < MOTION_MIN_SPEED_M_S
    ) {
        return;
    }

    if (!planner->initialized)
        motion_planner_init(planner);

    planner->cruise_speed_m_s = cruiseSpeed_m_s;
}


// ==========================================
// RESET
// ==========================================

void motion_planner_reset(
    MotionPlanner *planner
) {

    if (planner == NULL)
        return;

    double savedCruise = planner->initialized &&
                         isfinite(planner->cruise_speed_m_s) &&
                         planner->cruise_speed_m_s >= MOTION_MIN_SPEED_M_S
                             ? planner->cruise_speed_m_s
                             : MOTION_CRUISE_SPEED_M_S;

    planner->current_linear_velocity_m_s = 0.0;
    planner->current_angular_velocity_rad_s = 0.0;
    planner->cruise_speed_m_s = savedCruise;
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

    double targetLinearVelocity = 0.0;
    double targetAngularVelocity = 0.0;

    command->line_tracking = lineCommand->valid;

    if (lineCommand->valid) {

        if (
            !isfinite(lineCommand->lateral_error_mm) ||
            !isfinite(lineCommand->angular_velocity_rad_s)
        ) {
            return false;
        }

        double baseCruise =
            (isfinite(planner->cruise_speed_m_s) &&
             planner->cruise_speed_m_s >= MOTION_MIN_SPEED_M_S)
                ? planner->cruise_speed_m_s
                : MOTION_CRUISE_SPEED_M_S;

        if (
            isfinite(lineCommand->speed_limit_m_s) &&
            lineCommand->speed_limit_m_s > 0.0 &&
            lineCommand->speed_limit_m_s < baseCruise
        ) {
            baseCruise = lineCommand->speed_limit_m_s;
        }

        if (lineCommand->recovery_mode) {
            // Recovery turns in place when line is missing, or crawls very gently
            targetLinearVelocity = lineCommand->recovery_reverse
                ? -LINE_RECOVERY_SPEED_M_S
                : 0.0;
        } else {
            targetLinearVelocity = baseCruise;
        }

        double deviationFactor = clamp_value(
            fabs(lineCommand->lateral_error_mm) / MOTION_ERROR_FULL_SCALE_MM,
            0.0,
            1.0
        );

        // Speed-sensitive error reduction: the faster the robot goes, the less
        // lateral error it can tolerate. This prevents high-speed returns from
        // drifting off the line and missing junctions.
        double speedRatio =
            fabs(targetLinearVelocity) / MOTION_SPEED_RUN_CRUISE_M_S;
        double speedFactor =
            1.0 - MOTION_ERROR_SPEED_REDUCTION * deviationFactor *
                (1.0 + speedRatio);

        // Emergency slowdown: if lateral error exceeds half the full scale,
        // cut speed aggressively regardless of speed ratio. This prevents
        // the robot from drifting off the line at high speed.
        if (deviationFactor > 0.50) {
            double emergencyFactor = 1.0 - (deviationFactor - 0.50) * 2.0;
            emergencyFactor = clamp_value(emergencyFactor, 0.10, 1.0);
            speedFactor = fmin(speedFactor, emergencyFactor);
        }

        speedFactor = clamp_value(speedFactor, 0.10, 1.0);

        targetLinearVelocity *= speedFactor;

        if (
            !lineCommand->recovery_mode &&
            targetLinearVelocity < MOTION_MIN_SPEED_M_S
        ) {
            targetLinearVelocity = MOTION_MIN_SPEED_M_S;
        }

        targetAngularVelocity = clamp_value(
            lineCommand->angular_velocity_rad_s,
            -LINE_MAX_ANGULAR_VELOCITY,
            LINE_MAX_ANGULAR_VELOCITY
        );

        double angularMagnitude = fabs(targetAngularVelocity);

        if (angularMagnitude > 0.001) {
            double curveSpeedLimit =
                MOTION_MAX_LATERAL_ACCEL_M_S2 / angularMagnitude;

            if (fabs(targetLinearVelocity) > curveSpeedLimit) {
                targetLinearVelocity =
                    (targetLinearVelocity >= 0.0)
                        ? curveSpeedLimit
                        : -curveSpeedLimit;
            }
        }
    }

    double currentV = planner->current_linear_velocity_m_s;
    bool reversing = (targetLinearVelocity * currentV) < 0.0;
    bool slowing = fabs(targetLinearVelocity) < fabs(currentV);

    double linearRate =
        (reversing || slowing)
            ? MOTION_MAX_DECEL_M_S2
            : MOTION_MAX_ACCEL_M_S2;

    planner->current_linear_velocity_m_s = move_toward(
        currentV,
        targetLinearVelocity,
        linearRate * dt_seconds
    );

    planner->current_angular_velocity_rad_s = move_toward(
        planner->current_angular_velocity_rad_s,
        targetAngularVelocity,
        MOTION_MAX_ANGULAR_ACCEL_RAD_S2 * dt_seconds
    );

    command->linear_velocity_m_s = planner->current_linear_velocity_m_s;
    command->angular_velocity_rad_s = planner->current_angular_velocity_rad_s;
    command->valid = true;

    return true;
}
