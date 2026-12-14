
#include "motor_control.h"
#include "config.h"

#include <math.h>
#include <stddef.h>


// ==========================================
// CALCULATE DIFFERENTIAL DRIVE SPEEDS
// ==========================================

bool motor_control_calculate(
    const MotionCommand *motion,
    MotorWheelCommand *wheelCommand
) {

    if (
        motion == NULL ||
        wheelCommand == NULL ||
        !motion->valid ||
        !isfinite(motion->linear_velocity_m_s) ||
        !isfinite(motion->angular_velocity_rad_s) ||
        WHEEL_RADIUS_M <= 0.0 ||
        WHEEL_TRACK_M <= 0.0
    ) {

        return false;
    }


    // ======================================
    // DIFFERENTIAL DRIVE KINEMATICS
    // ======================================

    double halfTrack =
        WHEEL_TRACK_M / 2.0;


    double leftLinearVelocity =
        motion->linear_velocity_m_s -
        motion->angular_velocity_rad_s * halfTrack;


    double rightLinearVelocity =
        motion->linear_velocity_m_s +
        motion->angular_velocity_rad_s * halfTrack;


    // ======================================
    // CONVERT TO WHEEL ANGULAR VELOCITY
    // ======================================

    double leftWheelSpeed =
        leftLinearVelocity / WHEEL_RADIUS_M;


    double rightWheelSpeed =
        rightLinearVelocity / WHEEL_RADIUS_M;


    // ======================================
    // CHECK MOTOR SPEED LIMIT
    // ======================================

    double maximumMagnitude =
        fmax(
            fabs(leftWheelSpeed),
            fabs(rightWheelSpeed)
        );


    wheelCommand->saturated = false;


    if (
        maximumMagnitude >
        MAX_WHEEL_ANGULAR_SPEED
    ) {

        // Preserve the wheel speed ratio
        // to maintain the requested curvature.

        double scale =
            MAX_WHEEL_ANGULAR_SPEED /
            maximumMagnitude;


        leftWheelSpeed *= scale;

        rightWheelSpeed *= scale;

        wheelCommand->saturated = true;
    }


    // ======================================
    // STORE FINAL COMMAND
    // ======================================

    wheelCommand->left_wheel_rad_s =
        leftWheelSpeed;

    wheelCommand->right_wheel_rad_s =
        rightWheelSpeed;


    return true;
}


// ==========================================
// APPLY SPEEDS TO WEBOTS MOTORS
// ==========================================

bool motor_control_apply(
    const RobotDevices *devices,
    const MotorWheelCommand *wheelCommand
) {

    if (
        devices == NULL ||
        wheelCommand == NULL ||
        !isfinite(wheelCommand->left_wheel_rad_s) ||
        !isfinite(wheelCommand->right_wheel_rad_s)
    ) {

        return false;
    }


    robot_devices_set_wheel_speeds(
        devices,
        wheelCommand->left_wheel_rad_s,
        wheelCommand->right_wheel_rad_s
    );


    return true;
}


// ==========================================
// COMPLETE MOTOR UPDATE
// ==========================================

bool motor_control_update(
    const RobotDevices *devices,
    const MotionCommand *motion,
    MotorWheelCommand *wheelCommand
) {

    if (
        devices == NULL ||
        motion == NULL ||
        wheelCommand == NULL
    ) {

        return false;
    }


    if (
        !motor_control_calculate(
            motion,
            wheelCommand
        )
    ) {

        return false;
    }


    return motor_control_apply(
        devices,
        wheelCommand
    );
}
