
#include "odometry.h"

#include "config.h"

#include <math.h>
#include <string.h>
#include <stddef.h>


// ==========================================
// NORMALIZE ANGLE
// ==========================================

static double normalize_angle(double angle) {

    while (angle > MAZE_PI)
        angle -= 2.0 * MAZE_PI;

    while (angle < -MAZE_PI)
        angle += 2.0 * MAZE_PI;

    return angle;
}


// ==========================================
// INITIALIZE ODOMETRY
// ==========================================

bool odometry_init(
    Odometry *odometry,
    const RobotDevices *devices,
    double startX_mm,
    double startY_mm,
    double startHeading_rad
) {

    if (
        odometry == NULL ||
        devices == NULL ||
        !isfinite(startX_mm) ||
        !isfinite(startY_mm) ||
        !isfinite(startHeading_rad)
    ) {
        return false;
    }


    // --------------------------------------
    // Read initial encoder positions
    // --------------------------------------

    double leftEncoder =
        robot_devices_get_left_encoder(devices);

    double rightEncoder =
        robot_devices_get_right_encoder(devices);


    if (
        !isfinite(leftEncoder) ||
        !isfinite(rightEncoder)
    ) {
        return false;
    }


    // --------------------------------------
    // Reset state
    // --------------------------------------

    memset(
        odometry,
        0,
        sizeof(*odometry)
    );


    odometry->previous_left_encoder =
        leftEncoder;

    odometry->previous_right_encoder =
        rightEncoder;


    // --------------------------------------
    // Set initial position
    // --------------------------------------

    odometry->pose.x_mm = startX_mm;

    odometry->pose.y_mm = startY_mm;

    odometry->pose.heading_rad =
        normalize_angle(startHeading_rad);


    odometry->initialized = true;

    return true;
}


// ==========================================
// UPDATE POSITION FROM ENCODERS
// ==========================================

bool odometry_update(
    Odometry *odometry,
    const RobotDevices *devices,
    double dt_seconds
) {

    if (
        odometry == NULL ||
        devices == NULL ||
        !odometry->initialized ||
        !isfinite(dt_seconds) ||
        dt_seconds <= 0.0 ||
        WHEEL_RADIUS_M <= 0.0 ||
        WHEEL_TRACK_M <= 0.0
    ) {
        return false;
    }


    // ======================================
    // READ CURRENT ENCODERS
    // ======================================

    double currentLeft =
        robot_devices_get_left_encoder(devices);

    double currentRight =
        robot_devices_get_right_encoder(devices);


    if (
        !isfinite(currentLeft) ||
        !isfinite(currentRight)
    ) {
        return false;
    }


    // ======================================
    // CALCULATE WHEEL ANGULAR DISPLACEMENT
    // ======================================

    double deltaLeftRad =
        (currentLeft - odometry->previous_left_encoder)
        * LEFT_ENCODER_SIGN;

    double deltaRightRad =
        (currentRight - odometry->previous_right_encoder)
        * RIGHT_ENCODER_SIGN;


    // ======================================
    // CALCULATE WHEEL TRAVEL IN MILLIMETERS
    // ======================================

    double wheelRadius_mm =
        WHEEL_RADIUS_M * 1000.0;

    double wheelTrack_mm =
        WHEEL_TRACK_M * 1000.0;

    double deltaLeft_mm =
        deltaLeftRad * wheelRadius_mm;

    double deltaRight_mm =
        deltaRightRad * wheelRadius_mm;


    // ======================================
    // CALCULATE CENTER DISPLACEMENT
    // ======================================

    double deltaDistance_mm =
        (deltaLeft_mm + deltaRight_mm) / 2.0;


    // ======================================
    // CALCULATE ROTATION
    // ======================================

    double deltaHeading_rad =
        (deltaRight_mm - deltaLeft_mm) /
        wheelTrack_mm;


    // ======================================
    // MIDPOINT INTEGRATION
    // ======================================

    double previousHeading =
        odometry->pose.heading_rad;

    double middleHeading =
        previousHeading +
        deltaHeading_rad / 2.0;


    // ======================================
    // UPDATE GLOBAL POSITION
    // ======================================

    odometry->pose.x_mm +=
        deltaDistance_mm * cos(middleHeading);

    odometry->pose.y_mm +=
        deltaDistance_mm * sin(middleHeading);


    // ======================================
    // UPDATE HEADING
    // ======================================

    odometry->pose.heading_rad =
        normalize_angle(
            previousHeading + deltaHeading_rad
        );


    // ======================================
    // UPDATE TRAVEL DISTANCE
    // ======================================

    odometry->pose.distance_mm +=
        fabs(deltaDistance_mm);


    // ======================================
    // ESTIMATE VELOCITIES
    // ======================================

    odometry->pose.linear_velocity_mm_s =
        deltaDistance_mm / dt_seconds;

    odometry->pose.angular_velocity_rad_s =
        deltaHeading_rad / dt_seconds;


    // ======================================
    // SAVE CURRENT ENCODER POSITIONS
    // ======================================

    odometry->previous_left_encoder =
        currentLeft;

    odometry->previous_right_encoder =
        currentRight;


    return true;
}


// ==========================================
// GET ROBOT POSE
// ==========================================

const RobotPose *odometry_get_pose(
    const Odometry *odometry
) {

    if (
        odometry == NULL ||
        !odometry->initialized
    ) {
        return NULL;
    }

    return &odometry->pose;
}
