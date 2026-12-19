#include "robot_devices.h"
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/distance_sensor.h>
#include <webots/gyro.h>
#include <webots/accelerometer.h>

#include <stdio.h>
#include <math.h>
#include <string.h>


// ==========================================
// LIMIT MOTOR SPEED
// ==========================================

static double limit_motor_speed(double speed) {

    if (!isfinite(speed))
        return 0.0;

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

    wb_motor_set_position(devices->leftMotor, INFINITY);
    wb_motor_set_position(devices->rightMotor, INFINITY);
    wb_motor_set_velocity(devices->leftMotor, 0.0);
    wb_motor_set_velocity(devices->rightMotor, 0.0);


    // --------------------------------------
    // Enable encoders
    // --------------------------------------

    wb_position_sensor_enable(devices->leftEncoder, TIME_STEP_MS);
    wb_position_sensor_enable(devices->rightEncoder, TIME_STEP_MS);


    // --------------------------------------
    // Initialize 21 CNY70 infrared sensors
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


    // --------------------------------------
    // Initialize ICM-42688 6-axis IMU
    // (Gyro + Accelerometer, graceful fallback if absent)
    // --------------------------------------

    devices->gyro = wb_robot_get_device(IMU_GYRO_DEVICE_NAME);
    if (devices->gyro) {
        wb_gyro_enable(devices->gyro, TIME_STEP_MS);
        devices->hasGyro = true;
    }

    devices->accelerometer = wb_robot_get_device(IMU_ACCEL_DEVICE_NAME);
    if (devices->accelerometer) {
        wb_accelerometer_enable(devices->accelerometer, TIME_STEP_MS);
        devices->hasAccelerometer = true;
    }


    printf("\n");
    printf("=================================\n");
    printf(" ROBOT DEVICES INITIALIZED\n");
    printf("=================================\n");
    printf("Left motor: OK\n");
    printf("Right motor: OK\n");
    printf("Left encoder: OK\n");
    printf("Right encoder: OK\n");
    printf("CNY70 IR sensors: %d (3x7)\n", SENSOR_COUNT * SENSOR_ROW_COUNT);
    printf("ICM-42688 Gyro: %s\n", devices->hasGyro ? "OK" : "NOT FOUND (encoder fallback)");
    printf("ICM-42688 Accel: %s\n", devices->hasAccelerometer ? "OK" : "NOT FOUND");
    printf("=================================\n");

    return 1;
}


// ==========================================
// CALIBRATE ICM-42688 GYRO BIAS AT REST
// ==========================================

bool robot_devices_calibrate_imu(
    RobotDevices *devices,
    int samples
) {

    if (devices == NULL || samples <= 0)
        return false;

    if (!devices->hasGyro) {
        devices->gyroBiasZ_rad_s = 0.0;
        devices->gyroCalibrated = false;
        return true;
    }

    robot_devices_set_wheel_speeds(devices, 0.0, 0.0);

    double sumZ = 0.0;
    int validCount = 0;

    for (int i = 0; i < samples; i++) {

        if (wb_robot_step(TIME_STEP_MS) == -1)
            return false;

        const double *g = wb_gyro_get_values(devices->gyro);
        if (g != NULL && isfinite(g[2])) {
            sumZ += g[2] * IMU_GYRO_Z_SIGN;
            validCount++;
        }
    }

    if (validCount > 0) {
        devices->gyroBiasZ_rad_s = sumZ / (double)validCount;
        devices->gyroCalibrated = true;
    } else {
        devices->gyroBiasZ_rad_s = 0.0;
        devices->gyroCalibrated = false;
    }

    printf(
        "ICM-42688 Gyro Z bias calibrated: %.6f rad/s (%d samples)\n",
        devices->gyroBiasZ_rad_s,
        validCount
    );

    return true;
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

    wb_motor_set_velocity(devices->leftMotor, leftSpeed);
    wb_motor_set_velocity(devices->rightMotor, rightSpeed);
}


// ==========================================
// ENCODER READINGS
// ==========================================

double robot_devices_get_left_encoder(
    const RobotDevices *devices
) {

    if (devices == NULL)
        return NAN;

    return wb_position_sensor_get_value(devices->leftEncoder);
}


double robot_devices_get_right_encoder(
    const RobotDevices *devices
) {

    if (devices == NULL)
        return NAN;

    return wb_position_sensor_get_value(devices->rightEncoder);
}


// ==========================================
// CNY70 SENSOR READINGS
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

    return wb_distance_sensor_get_value(devices->sensors[row][index]);
}


// ==========================================
// ICM-42688 IMU READINGS
// ==========================================

bool robot_devices_get_gyro_z(
    const RobotDevices *devices,
    double *yawRate_rad_s
) {

    if (devices == NULL || yawRate_rad_s == NULL || !devices->hasGyro)
        return false;

    const double *g = wb_gyro_get_values(devices->gyro);
    if (g == NULL || !isfinite(g[2]))
        return false;

    *yawRate_rad_s = (g[2] * IMU_GYRO_Z_SIGN) - devices->gyroBiasZ_rad_s;
    return isfinite(*yawRate_rad_s);
}


bool robot_devices_get_accel(
    const RobotDevices *devices,
    double accel_m_s2[3]
) {

    if (devices == NULL || accel_m_s2 == NULL || !devices->hasAccelerometer)
        return false;

    const double *a = wb_accelerometer_get_values(devices->accelerometer);
    if (a == NULL || !isfinite(a[0]) || !isfinite(a[1]) || !isfinite(a[2]))
        return false;

    accel_m_s2[0] = a[0];
    accel_m_s2[1] = a[1];
    accel_m_s2[2] = a[2];
    return true;
}
