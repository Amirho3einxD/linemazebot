
#ifndef SENSORS_H
#define SENSORS_H

#include <stdbool.h>
#include "robot_devices.h"


// ==========================================
// SENSOR CALIBRATION DATA
// ==========================================

typedef struct {

    double whiteReference[SENSOR_ROW_COUNT][SENSOR_COUNT];

    double blackReference[SENSOR_ROW_COUNT][SENSOR_COUNT];

    // Online adaptive ambient-lighting reference (auto-tracks shadows & bright glare!)
    double liveWhiteRef;
    double liveBlackRef;
    bool adaptiveInitialized;

} SensorCalibration;


// ==========================================
// SENSOR FRAME
// ==========================================

typedef struct {

    // Original Webots readings
    double raw[SENSOR_ROW_COUNT][SENSOR_COUNT];

    // Normalized darkness: 0.0 = white, 1.0 = black
    double darkness[SENSOR_ROW_COUNT][SENSOR_COUNT];

    // Indicates whether each reading is valid
    bool valid[SENSOR_ROW_COUNT][SENSOR_COUNT];

} SensorFrame;


// ==========================================
// PUBLIC FUNCTIONS
// ==========================================

void sensors_calibration_init(
    SensorCalibration *calibration
);

bool sensors_read_frame(
    const RobotDevices *devices,
    SensorCalibration *calibration,
    SensorFrame *frame
);

#endif
