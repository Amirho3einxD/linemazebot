#ifndef ODOMETRY_H
#define ODOMETRY_H

#include <stdbool.h>

#include "robot_devices.h"


// ==========================================
// ROBOT POSE
// ==========================================

typedef struct {

    // Global position of the wheel axle midpoint in millimeters
    double x_mm;
    double y_mm;

    // Heading in radians
    // 0 = +X (East), +PI/2 = +Y (North), +/-PI = -X (West), -PI/2 = -Y (South)
    double heading_rad;

    // Accumulated unsigned travel distance (mm)
    double distance_mm;

    // Signed forward displacement accumulated since start (mm)
    double signed_distance_mm;

    // Estimated velocities
    double linear_velocity_mm_s;
    double angular_velocity_rad_s;

    // True if IMU gyro provided the latest heading update
    bool using_imu_heading;

} RobotPose;


// ==========================================
// ODOMETRY STATE
// ==========================================

typedef struct {

    bool initialized;

    // Previous encoder readings (rad)
    double previous_left_encoder;
    double previous_right_encoder;

    // Current estimated robot pose
    RobotPose pose;

} Odometry;


// ==========================================
// INITIALIZATION
// ==========================================

bool odometry_init(
    Odometry *odometry,
    const RobotDevices *devices,
    double startX_mm,
    double startY_mm,
    double startHeading_rad
);


// ==========================================
// POSITION UPDATE (ENCODERS + ICM-42688 GYRO)
// ==========================================

bool odometry_update(
    Odometry *odometry,
    const RobotDevices *devices,
    double dt_seconds
);


// ==========================================
// CORRIDOR HEADING & LOOP-CLOSURE CORRECTION
// ==========================================

void odometry_blend_heading_toward_cardinal(
    Odometry *odometry,
    double alpha
);

void odometry_correct_position(
    Odometry *odometry,
    double x_mm,
    double y_mm
);


// ==========================================
// GET CURRENT POSE
// ==========================================

const RobotPose *odometry_get_pose(
    const Odometry *odometry
);


#endif
