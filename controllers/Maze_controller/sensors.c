
#include "sensors.h"

#include <math.h>
#include <stddef.h>


// ==========================================
// LIMIT VALUE
// ==========================================

static double clamp_value(
    double value,
    double minimum,
    double maximum
) {

    if (value < minimum)
        return minimum;

    if (value > maximum)
        return maximum;

    return value;
}


// ==========================================
// INITIALIZE SENSOR CALIBRATION
// ==========================================

void sensors_calibration_init(
    SensorCalibration *calibration
) {

    if (calibration == NULL)
        return;

    for (int row = 0; row < SENSOR_ROW_COUNT; row++) {

        for (int i = 0; i < SENSOR_COUNT; i++) {

            calibration->whiteReference[row][i] =
                SENSOR_WHITE_REFERENCE;

            calibration->blackReference[row][i] =
                SENSOR_BLACK_REFERENCE;
        }
    }
}


// ==========================================
// READ AND PROCESS ALL SENSORS
// ==========================================

bool sensors_read_frame(
    const RobotDevices *devices,
    const SensorCalibration *calibration,
    SensorFrame *frame
) {

    if (
        devices == NULL ||
        calibration == NULL ||
        frame == NULL
    ) {
        return false;
    }

    bool allValid = true;

    for (int row = 0; row < SENSOR_ROW_COUNT; row++) {

        for (int i = 0; i < SENSOR_COUNT; i++) {

            // ----------------------------------
            // Read raw sensor value
            // ----------------------------------

            double rawValue =
                robot_devices_get_sensor_value(
                    devices,
                    row,
                    i
                );

            frame->raw[row][i] = rawValue;


            // ----------------------------------
            // Validate sensor reading
            // ----------------------------------

            double white =
                calibration->whiteReference[row][i];

            double black =
                calibration->blackReference[row][i];

            double contrast = white - black;

            if (
                !isfinite(rawValue) ||
                !isfinite(white) ||
                !isfinite(black) ||
                contrast < SENSOR_MIN_CONTRAST
            ) {

                frame->valid[row][i] = false;

                frame->darkness[row][i] = 0.0;

                allValid = false;

                continue;
            }


            // ----------------------------------
            // Normalize darkness
            // ----------------------------------

            double darkness =
                (white - rawValue) / contrast;

            darkness = clamp_value(
                darkness,
                0.0,
                1.0
            );


            // ----------------------------------
            // Store processed sensor data
            // ----------------------------------

            frame->darkness[row][i] = darkness;

            frame->valid[row][i] = true;
        }
    }

    return allValid;
}
