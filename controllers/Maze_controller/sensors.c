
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

    calibration->liveWhiteRef = SENSOR_WHITE_REFERENCE;
    calibration->liveBlackRef = SENSOR_BLACK_REFERENCE;
    calibration->adaptiveInitialized = false;
}


// ==========================================
// READ AND PROCESS ALL SENSORS
// ==========================================

bool sensors_read_frame(
    const RobotDevices *devices,
    SensorCalibration *calibration,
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
    double frameMax = -1e9;
    double frameMin = 1e9;
    int validCount = 0;

    // Pass 1: Read all 21 raw CNY70 values and measure live frame luminance bounds
    for (int row = 0; row < SENSOR_ROW_COUNT; row++) {
        for (int i = 0; i < SENSOR_COUNT; i++) {
            double rawValue = robot_devices_get_sensor_value(devices, row, i);
            frame->raw[row][i] = rawValue;
            if (isfinite(rawValue)) {
                if (rawValue > frameMax) frameMax = rawValue;
                if (rawValue < frameMin) frameMin = rawValue;
                validCount++;
            } else {
                allValid = false;
            }
        }
    }

    // Pass 2: Online adaptive white-floor tracking (handles dim shadows, bright glare,
    // and ambient lighting transitions without drifting on solid black Goal pads!)
    if (validCount >= 7 && isfinite(frameMax) && isfinite(frameMin)) {
        double spread = frameMax - frameMin;

        if (!calibration->adaptiveInitialized) {
            calibration->liveWhiteRef =
                (frameMax >= SENSOR_ADAPTIVE_MIN_WHITE)
                    ? frameMax
                    : SENSOR_WHITE_REFERENCE;
            calibration->liveBlackRef = SENSOR_BLACK_REFERENCE;
            calibration->adaptiveInitialized = true;
        } else {
            bool onSolidDarkPad =
                (frameMax < SENSOR_ADAPTIVE_MIN_WHITE && spread < 120.0);

            if (!onSolidDarkPad && frameMax >= SENSOR_ADAPTIVE_MIN_WHITE) {
                double alpha = (frameMax > calibration->liveWhiteRef)
                    ? SENSOR_ADAPTIVE_ALPHA_UP
                    : SENSOR_ADAPTIVE_ALPHA_DOWN;
                calibration->liveWhiteRef =
                    (1.0 - alpha) * calibration->liveWhiteRef + alpha * frameMax;
            }
        }

        calibration->liveWhiteRef =
            clamp_value(calibration->liveWhiteRef, SENSOR_ADAPTIVE_MIN_WHITE, 1020.0);
    }

    double adaptiveWhite = calibration->liveWhiteRef;
    double adaptiveBlack = fmin(SENSOR_BLACK_REFERENCE, adaptiveWhite * 0.25);
    double adaptiveContrast = fmax(180.0, adaptiveWhite - adaptiveBlack);

    // Pass 3: Normalize darkness against adaptive floor reference
    for (int row = 0; row < SENSOR_ROW_COUNT; row++) {

        for (int i = 0; i < SENSOR_COUNT; i++) {

            double rawValue = frame->raw[row][i];

            if (!isfinite(rawValue) || adaptiveContrast < SENSOR_MIN_CONTRAST) {
                frame->valid[row][i] = false;
                frame->darkness[row][i] = 0.0;
                allValid = false;
                continue;
            }

            double darkness = (adaptiveWhite - rawValue) / adaptiveContrast;
            darkness = clamp_value(darkness, 0.0, 1.0);

            frame->darkness[row][i] = darkness;
            frame->valid[row][i] = true;
        }
    }

    return allValid;
}
