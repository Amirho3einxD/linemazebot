
#ifndef ODOMETRY_H
#define ODOMETRY_H

#include <stdbool.h>

#include "robot_devices.h"


// ==========================================
// ROBOT POSE
// ==========================================

typedef struct {

    // Global position in millimeters
    double x_mm;
    double y_mm;

    // Heading in radians
    // 0 = +X (forward)
    // Positive = counterclockwise (left)

    double heading_rad;

    // Accumulated center travel distance
    double distance_mm;

    // Estimated velocities
    double linear_velocity_mm_s;
    double angular_velocity_rad_s;

} RobotPose;


// ==========================================
// ODOMETRY STATE
// ==========================================

typedef struct {

    bool initialized;

    // Previous encoder readings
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
// POSITION UPDATE
// ==========================================

bool odometry_update(
    Odometry *odometry,
    const RobotDevices *devices,
    double dt_seconds
);


// ==========================================
// GET CURRENT POSE
// ==========================================

const RobotPose *odometry_get_pose(
    const Odometry *odometry
);


#endif
