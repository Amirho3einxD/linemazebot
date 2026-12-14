
#ifndef ROBOT_DEVICES_H
#define ROBOT_DEVICES_H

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

    // 3 x 7 infrared sensors
    WbDeviceTag sensors[SENSOR_ROW_COUNT][SENSOR_COUNT];

} RobotDevices;


// ==========================================
// DEVICE INITIALIZATION
// ==========================================

int robot_devices_init(RobotDevices *devices);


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
// SENSOR INTERFACE
// ==========================================

double robot_devices_get_sensor_value(
    const RobotDevices *devices,
    int row,
    int index
);


#endif
