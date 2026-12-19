#ifndef ROBOT_DEVICES_H
#define ROBOT_DEVICES_H

#include <stdbool.h>
#include <webots/robot.h>
#include "config.h"


// ==========================================
// ROBOT DEVICE COLLECTION
// ==========================================

typedef struct {

    // Drive motors
    WbDeviceTag leftMotor;
    WbDeviceTag rightMotor;

    // Wheel encoders
    WbDeviceTag leftEncoder;
    WbDeviceTag rightEncoder;

    // 3 x 7 CNY70 infrared sensors
    WbDeviceTag sensors[SENSOR_ROW_COUNT][SENSOR_COUNT];

    // 6-axis IMU (ICM-42688 / IM-621): optional in older worlds
    WbDeviceTag gyro;
    WbDeviceTag accelerometer;

    bool hasGyro;
    bool hasAccelerometer;

    // Calibrated stationary gyro Z bias (rad/s)
    double gyroBiasZ_rad_s;
    bool gyroCalibrated;

} RobotDevices;


// ==========================================
// DEVICE INITIALIZATION
// ==========================================

int robot_devices_init(RobotDevices *devices);

bool robot_devices_calibrate_imu(
    RobotDevices *devices,
    int samples
);


// ==========================================
// MOTOR INTERFACE
// ==========================================

void robot_devices_set_wheel_speeds(
    const RobotDevices *devices,
    double leftSpeed,
    double rightSpeed
);


// ==========================================
// ENCODER INTERFACE
// ==========================================

double robot_devices_get_left_encoder(
    const RobotDevices *devices
);

double robot_devices_get_right_encoder(
    const RobotDevices *devices
);


// ==========================================
// SENSOR INTERFACE (CNY70)
// ==========================================

double robot_devices_get_sensor_value(
    const RobotDevices *devices,
    int row,
    int index
);


// ==========================================
// IMU INTERFACE (ICM-42688)
// ==========================================

bool robot_devices_get_gyro_z(
    const RobotDevices *devices,
    double *yawRate_rad_s
);

bool robot_devices_get_accel(
    const RobotDevices *devices,
    double accel_m_s2[3]
);


#endif
