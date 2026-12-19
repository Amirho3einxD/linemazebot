#include "odometry.h"

#include "config.h"

#include <math.h>
#include <string.h>
#include <stddef.h>


// ==========================================
// NORMALIZE ANGLE TO [-PI, +PI]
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

    double leftEncoder = robot_devices_get_left_encoder(devices);
    double rightEncoder = robot_devices_get_right_encoder(devices);

    if (!isfinite(leftEncoder) || !isfinite(rightEncoder))
        return false;

    memset(odometry, 0, sizeof(*odometry));

    odometry->previous_left_encoder = leftEncoder;
    odometry->previous_right_encoder = rightEncoder;

    odometry->pose.x_mm = startX_mm;
    odometry->pose.y_mm = startY_mm;
    odometry->pose.heading_rad = normalize_angle(startHeading_rad);
    odometry->pose.using_imu_heading = devices->hasGyro;

    odometry->initialized = true;

    return true;
}


// ==========================================
// UPDATE POSITION FROM ENCODERS + ICM-42688 GYRO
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

    double currentLeft = robot_devices_get_left_encoder(devices);
    double currentRight = robot_devices_get_right_encoder(devices);

    if (!isfinite(currentLeft) || !isfinite(currentRight))
        return false;

    double deltaLeftRad =
        (currentLeft - odometry->previous_left_encoder) * LEFT_ENCODER_SIGN;

    double deltaRightRad =
        (currentRight - odometry->previous_right_encoder) * RIGHT_ENCODER_SIGN;

    double wheelRadius_mm = WHEEL_RADIUS_M * 1000.0;
    double wheelTrack_mm = WHEEL_TRACK_M * 1000.0;

    double deltaLeft_mm = deltaLeftRad * wheelRadius_mm;
    double deltaRight_mm = deltaRightRad * wheelRadius_mm;

    double deltaDistance_mm = (deltaLeft_mm + deltaRight_mm) / 2.0;

    // Prefer ICM-42688 Z-axis gyro for rotation (immune to wheel slip);
    // fall back cleanly to differential wheel encoders if gyro is absent.
    double gyroRate_rad_s = 0.0;
    double deltaHeading_rad = 0.0;

    if (robot_devices_get_gyro_z(devices, &gyroRate_rad_s)) {
        deltaHeading_rad = gyroRate_rad_s * dt_seconds;
        odometry->pose.using_imu_heading = true;
    } else {
        deltaHeading_rad = (deltaRight_mm - deltaLeft_mm) / wheelTrack_mm;
        odometry->pose.using_imu_heading = false;
    }

    double previousHeading = odometry->pose.heading_rad;
    double middleHeading = previousHeading + deltaHeading_rad / 2.0;

    odometry->pose.x_mm += deltaDistance_mm * cos(middleHeading);
    odometry->pose.y_mm += deltaDistance_mm * sin(middleHeading);

    odometry->pose.heading_rad =
        normalize_angle(previousHeading + deltaHeading_rad);

    odometry->pose.distance_mm += fabs(deltaDistance_mm);
    odometry->pose.signed_distance_mm += deltaDistance_mm;

    odometry->pose.linear_velocity_mm_s = deltaDistance_mm / dt_seconds;
    odometry->pose.angular_velocity_rad_s = deltaHeading_rad / dt_seconds;

    odometry->previous_left_encoder = currentLeft;
    odometry->previous_right_encoder = currentRight;

    return true;
}


// ==========================================
// SMOOTHLY ALIGN HEADING TO NEAREST CARDINAL
// ==========================================

void odometry_blend_heading_toward_cardinal(
    Odometry *odometry,
    double alpha
) {

    if (
        odometry == NULL ||
        !odometry->initialized ||
        !isfinite(alpha) ||
        alpha <= 0.0
    ) {
        return;
    }

    if (alpha > 1.0)
        alpha = 1.0;

    long q = lround(odometry->pose.heading_rad / (MAZE_PI / 2.0));
    double cardinalHeading = normalize_angle((double)q * (MAZE_PI / 2.0));

    double error = normalize_angle(cardinalHeading - odometry->pose.heading_rad);

    double maxSnapRad = odometry->pose.using_imu_heading
        ? ODOMETRY_HEADING_SNAP_MAX_RAD
        : 0.28;

    if (fabs(error) > maxSnapRad)
        return;

    odometry->pose.heading_rad =
        normalize_angle(odometry->pose.heading_rad + alpha * error);
}


// ==========================================
// RE-ANCHOR POSITION ON KNOWN NODE MATCH
// ==========================================

void odometry_correct_position(
    Odometry *odometry,
    double x_mm,
    double y_mm
) {

    if (
        odometry == NULL ||
        !odometry->initialized ||
        !isfinite(x_mm) ||
        !isfinite(y_mm)
    ) {
        return;
    }

    odometry->pose.x_mm = x_mm;
    odometry->pose.y_mm = y_mm;
}


// ==========================================
// GET ROBOT POSE
// ==========================================

const RobotPose *odometry_get_pose(
    const Odometry *odometry
) {

    if (odometry == NULL || !odometry->initialized)
        return NULL;

    return &odometry->pose;
}
