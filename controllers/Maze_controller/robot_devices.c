
#include "robot_devices.h"
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/distance_sensor.h>

#include <stdio.h>
#include <math.h>
#include <string.h>


// ==========================================
// LIMIT MOTOR SPEED
// ==========================================

static double limit_motor_speed(double speed) {

    if (speed > MAX_WHEEL_ANGULAR_SPEED)
        return MAX_WHEEL_ANGULAR_SPEED;

    if (speed < -MAX_WHEEL_ANGULAR_SPEED)
        return -MAX_WHEEL_ANGULAR_SPEED;

    return speed;
}


// ==========================================
// INITIALIZE ALL ROBOT DEVICES
// ==========================================

int robot_devices_init(RobotDevices *devices) {

    if (devices == NULL)
        return 0;

    memset(devices, 0, sizeof(*devices));

    // --------------------------------------
    // Motors
    // --------------------------------------

    devices->leftMotor =
        wb_robot_get_device("left wheel motor");

    devices->rightMotor =
        wb_robot_get_device("right wheel motor");


    // --------------------------------------
    // Encoders
    // --------------------------------------

    devices->leftEncoder =
        wb_robot_get_device("left wheel encoder");

    devices->rightEncoder =
        wb_robot_get_device("right wheel encoder");


    if (
        !devices->leftMotor ||
        !devices->rightMotor ||
        !devices->leftEncoder ||
        !devices->rightEncoder
    ) {

        fprintf(
            stderr,
            "ERROR: Motors or encoders not found.\n"
        );

        return 0;
    }


    // --------------------------------------
    // Configure motors
    // --------------------------------------

    wb_motor_set_position(
        devices->leftMotor,
        INFINITY
    );

    wb_motor_set_position(
        devices->rightMotor,
        INFINITY
    );

    wb_motor_set_velocity(
        devices->leftMotor,
        0.0
    );

    wb_motor_set_velocity(
        devices->rightMotor,
        0.0
    );


    // --------------------------------------
    // Enable encoders
    // --------------------------------------

    wb_position_sensor_enable(
        devices->leftEncoder,
        TIME_STEP_MS
    );

    wb_position_sensor_enable(
        devices->rightEncoder,
        TIME_STEP_MS
    );


    // --------------------------------------
    // Initialize 21 infrared sensors
    // --------------------------------------

    const char *rowNames[SENSOR_ROW_COUNT] = {
        "front",
        "middle",
        "rear"
    };

    char deviceName[32];

    for (int row = 0; row < SENSOR_ROW_COUNT; row++) {

        for (int i = 0; i < SENSOR_COUNT; i++) {

            snprintf(
                deviceName,
                sizeof(deviceName),
                "%s_%d",
                rowNames[row],
                i
            );

            devices->sensors[row][i] =
                wb_robot_get_device(deviceName);

            if (!devices->sensors[row][i]) {

                fprintf(
                    stderr,
                    "ERROR: Sensor %s not found.\n",
                    deviceName
                );

                return 0;
            }

            wb_distance_sensor_enable(
                devices->sensors[row][i],
                TIME_STEP_MS
            );
        }
    }


    printf("\n");
    printf("=================================\n");
    printf(" ROBOT DEVICES INITIALIZED\n");
    printf("=================================\n");

    printf("Left motor: OK\n");
    printf("Right motor: OK\n");

    printf("Left encoder: OK\n");
    printf("Right encoder: OK\n");

    printf(
        "Infrared sensors: %d\n",
        SENSOR_COUNT * SENSOR_ROW_COUNT
    );

    printf("=================================\n");

    return 1;
}


// ==========================================
// MOTOR CONTROL INTERFACE
// ==========================================

void robot_devices_set_wheel_speeds(
    const RobotDevices *devices,
    double leftSpeed,
    double rightSpeed
) {

    if (devices == NULL)
        return;

    leftSpeed = limit_motor_speed(leftSpeed);
    rightSpeed = limit_motor_speed(rightSpeed);

    wb_motor_set_velocity(
        devices->leftMotor,
        leftSpeed
    );

    wb_motor_set_velocity(
        devices->rightMotor,
        rightSpeed
    );
}


// ==========================================
// ENCODER READINGS
// ==========================================

double robot_devices_get_left_encoder(
    const RobotDevices *devices
) {

    if (devices == NULL)
        return NAN;

    return wb_position_sensor_get_value(
        devices->leftEncoder
    );
}


double robot_devices_get_right_encoder(
    const RobotDevices *devices
) {

    if (devices == NULL)
        return NAN;

    return wb_position_sensor_get_value(
        devices->rightEncoder
    );
}


// ==========================================
// SENSOR READINGS
// ==========================================

double robot_devices_get_sensor_value(
    const RobotDevices *devices,
    int row,
    int index
) {

    if (devices == NULL)
        return NAN;

    if (
        row < 0 ||
        row >= SENSOR_ROW_COUNT ||
        index < 0 ||
        index >= SENSOR_COUNT
    ) {
        return NAN;
    }

    return wb_distance_sensor_get_value(
        devices->sensors[row][index]
    );
}
