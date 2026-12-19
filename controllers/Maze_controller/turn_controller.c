#include "turn_controller.h"
#include "config.h"

#include <math.h>
#include <string.h>
#include <stddef.h>
#include <stdio.h>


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
// SET STOPPED OUTPUT
// ==========================================

static void set_zero_output(
    TurnOutput *output
) {

    output->wheels.left_wheel_rad_s = 0.0;
    output->wheels.right_wheel_rad_s = 0.0;
    output->wheels.saturated = false;
}


// ==========================================
// SCALE WHEEL SPEEDS IF SATURATED
// ==========================================

static void apply_wheel_limits(
    double leftSpeed,
    double rightSpeed,
    TurnOutput *output
) {

    output->wheels.saturated = false;

    double maximum = fmax(fabs(leftSpeed), fabs(rightSpeed));
    if (maximum > MAX_WHEEL_ANGULAR_SPEED) {
        double scale = MAX_WHEEL_ANGULAR_SPEED / maximum;
        leftSpeed *= scale;
        rightSpeed *= scale;
        output->wheels.saturated = true;
    }

    output->wheels.left_wheel_rad_s = leftSpeed;
    output->wheels.right_wheel_rad_s = rightSpeed;
}


// ==========================================
// CALCULATE TURN ANGLE (ICM-42688 OR ENCODER)
// Works identically for in-place pivots (R=0) and smooth arcs (R>0)
// ==========================================

static bool calculate_turn_angle(
    TurnController *controller,
    const RobotDevices *devices,
    double dt_seconds,
    double *angle
) {

    if (controller == NULL || devices == NULL || angle == NULL)
        return false;

    if (!controller->pivot_origin_captured) {
        double left = robot_devices_get_left_encoder(devices);
        double right = robot_devices_get_right_encoder(devices);
        if (!isfinite(left) || !isfinite(right))
            return false;

        controller->pivot_start_left = left;
        controller->pivot_start_right = right;
        controller->gyro_integrated_angle_rad = 0.0;
        controller->using_imu = devices->hasGyro;
        controller->pivot_origin_captured = true;
    }

    double gyroRate_rad_s = 0.0;
    if (controller->using_imu && robot_devices_get_gyro_z(devices, &gyroRate_rad_s)) {
        double dir = (double)controller->direction;
        controller->gyro_integrated_angle_rad += dir * gyroRate_rad_s * dt_seconds;

        if (controller->gyro_integrated_angle_rad < -0.30)
            return false;

        *angle = fmax(0.0, controller->gyro_integrated_angle_rad);
        return isfinite(*angle);
    }

    double currentLeft = robot_devices_get_left_encoder(devices);
    double currentRight = robot_devices_get_right_encoder(devices);

    if (!isfinite(currentLeft) || !isfinite(currentRight))
        return false;

    double leftDelta =
        (currentLeft - controller->pivot_start_left) * LEFT_ENCODER_SIGN;
    double rightDelta =
        (currentRight - controller->pivot_start_right) * RIGHT_ENCODER_SIGN;

    // Universal differential-drive yaw displacement (valid for both R=0 and R>0)
    double encAngle =
        (double)controller->direction *
        ((rightDelta - leftDelta) * WHEEL_RADIUS_M / WHEEL_TRACK_M);

    if (encAngle < -TURN_ENCODER_TOLERANCE_RAD)
        return false;

    *angle = fmax(0.0, encAngle);
    return isfinite(*angle);
}


// ==========================================
// CHECK CLOSED-LOOP LINE CAPTURE
// ==========================================

static bool line_captured_cleanly(
    const LineEstimateSet *lineEstimates,
    double tolerance_mm,
    double rowConsistency_mm
) {

    if (lineEstimates == NULL)
        return false;

    bool frontValid =
        lineEstimates->rows[ROW_FRONT].valid &&
        !lineEstimates->rows[ROW_FRONT].ambiguous;
    bool middleValid =
        lineEstimates->rows[ROW_MIDDLE].valid &&
        !lineEstimates->rows[ROW_MIDDLE].ambiguous;

    if (!frontValid || !middleValid)
        return false;

    return
        fabs(lineEstimates->rows[ROW_FRONT].position_mm) <= tolerance_mm &&
        fabs(lineEstimates->rows[ROW_MIDDLE].position_mm) <= tolerance_mm &&
        fabs(lineEstimates->rows[ROW_FRONT].position_mm -
             lineEstimates->rows[ROW_MIDDLE].position_mm) <=
            rowConsistency_mm;
}


// ==========================================
// INITIALIZATION & RESET
// ==========================================

void turn_controller_init(
    TurnController *controller
) {

    if (controller == NULL)
        return;

    memset(controller, 0, sizeof(*controller));
    controller->state = TURN_STATE_IDLE;
    controller->initialized = true;
}


void turn_controller_reset(
    TurnController *controller
) {

    if (controller == NULL)
        return;

    turn_controller_init(controller);
}


// ==========================================
// START TURN (IN-PLACE OR ARC)
// ==========================================

bool turn_controller_start_arc(
    TurnController *controller,
    TurnDirection direction,
    double targetAngle_rad,
    double turnRadius_mm
) {

    if (
        controller == NULL ||
        !controller->initialized ||
        (direction != TURN_DIRECTION_LEFT && direction != TURN_DIRECTION_RIGHT) ||
        !isfinite(targetAngle_rad) ||
        targetAngle_rad <= 0.0 ||
        !isfinite(turnRadius_mm) ||
        turnRadius_mm < 0.0 ||
        WHEEL_RADIUS_M <= 0.0 ||
        WHEEL_TRACK_M <= 0.0
    ) {
        return false;
    }

    if (
        controller->state == TURN_STATE_BRAKING ||
        controller->state == TURN_STATE_PIVOTING ||
        controller->state == TURN_STATE_ACQUIRING_LINE
    ) {
        return false;
    }

    controller->direction = direction;
    controller->target_angle_rad = targetAngle_rad;
    controller->turn_radius_mm = turnRadius_mm;

    controller->pivot_start_left = 0.0;
    controller->pivot_start_right = 0.0;
    controller->pivot_origin_captured = false;
    controller->brake_linear_velocity_m_s = 0.0;
    controller->brake_zero_elapsed_s = 0.0;
    controller->brake_prev_left = 0.0;
    controller->brake_prev_right = 0.0;
    controller->brake_prev_valid = false;
    controller->current_pivot_angular_rad_s = 0.0;

    controller->total_elapsed_s = 0.0;
    controller->state_elapsed_s = 0.0;
    controller->completed_angle_rad = 0.0;
    controller->gyro_integrated_angle_rad = 0.0;
    controller->using_imu = false;

    controller->acquire_distance_mm = 0.0;
    controller->diagnostic_elapsed_s = 0.0;
    controller->centered_frames = 0;
    controller->failure_reported = false;

    // Smooth forward arc turns enter curving immediately without a harsh full stop;
    // in-place pivots (R == 0) brake cleanly to rest first.
    controller->state = (turnRadius_mm > 1.0)
        ? TURN_STATE_PIVOTING
        : TURN_STATE_BRAKING;

    return true;
}


bool turn_controller_start(
    TurnController *controller,
    TurnDirection direction,
    double targetAngle_rad
) {

    return turn_controller_start_arc(controller, direction, targetAngle_rad, 0.0);
}


void turn_controller_set_entry_speed(
    TurnController *controller,
    double entryLinearVelocity_m_s
) {

    if (controller == NULL || !isfinite(entryLinearVelocity_m_s))
        return;

    controller->brake_linear_velocity_m_s = fmax(0.0, entryLinearVelocity_m_s);
}


// ==========================================
// UPDATE PIVOT / ARC TURN
// ==========================================

static bool update_pivot(
    TurnController *controller,
    const RobotDevices *devices,
    const LineEstimateSet *lineEstimates,
    double dt_seconds,
    TurnOutput *output
) {

    double completedAngle = 0.0;

    if (!calculate_turn_angle(controller, devices, dt_seconds, &completedAngle)) {
        if (!controller->failure_reported) {
            printf("TURN FAILED: reason=TURN_MEASUREMENT_ERROR\n");
            controller->failure_reported = true;
        }
        controller->state = TURN_STATE_FAILED;
        set_zero_output(output);
        return false;
    }

    controller->completed_angle_rad = completedAngle;

    double remainingAngle = controller->target_angle_rad - completedAngle;
    if (remainingAngle < 0.0)
        remainingAngle = 0.0;

    // Closed-loop sensor capture during turn:
    // - For non-180° turns (< 2.5 rad): capture any outgoing line once past
    //   TURN_MIN_DEPARTURE_ANGLE_RAD (~27.5 deg) so 45°, 60°, 90° corners and
    //   Y-junctions lock cleanly on the very first pass!
    // - For 180° return turns (>= 2.5 rad): ignore intermediate side branches and
    //   require tight +/-5 mm alignment within final 0.35 rad for zero-error return.
    bool is180Turn = (controller->target_angle_rad >= 2.5);
    bool inCaptureWindow = is180Turn
        ? (remainingAngle <= TURN_SENSOR_CAPTURE_WINDOW_RAD)
        : (completedAngle >= TURN_MIN_DEPARTURE_ANGLE_RAD);
    double captureTol = is180Turn
        ? TURN_180_CAPTURE_TOLERANCE_MM
        : TURN_SENSOR_CAPTURE_TOLERANCE_MM;
    double consistencyTol = is180Turn
        ? TURN_180_CAPTURE_TOLERANCE_MM
        : TURN_ACQUIRE_ROW_CONSISTENCY_MM;

    if (
        inCaptureWindow &&
        line_captured_cleanly(lineEstimates, captureTol, consistencyTol)
    ) {
        controller->state = TURN_STATE_COMPLETE;
        printf("TURN CAPTURED LINE CLOSED-LOOP: angle=%.2f/%.2f rad (R=%.1f mm)\n",
               completedAngle, controller->target_angle_rad, controller->turn_radius_mm);
        set_zero_output(output);
        return true;
    }

    // Nominal target angle reached -> verify line lock strictly in place (v = 0)
    if (remainingAngle <= TURN_ANGLE_TOLERANCE_RAD) {
        controller->state_elapsed_s = 0.0;
        controller->acquire_distance_mm = 0.0;
        controller->centered_frames = 0;
        controller->state = TURN_STATE_ACQUIRING_LINE;
        set_zero_output(output);
        return true;
    }

    double direction = (double)controller->direction;

    if (controller->turn_radius_mm > 1.0) {
        // Smooth forward circular arc turn (both wheels roll forward cleanly)
        double robotAngularSpeed = clamp_value(
            sqrt(2.0 * TURN_MAX_ANGULAR_DECEL_RAD_S2 * remainingAngle),
            TURN_ARC_MIN_ANGULAR_RAD_S,
            TURN_ARC_MAX_ANGULAR_RAD_S
        );

        double radius_m = controller->turn_radius_mm / 1000.0;
        double linearVelocity = robotAngularSpeed * radius_m;
        double halfTrack = WHEEL_TRACK_M / 2.0;

        double leftLinear = linearVelocity - direction * robotAngularSpeed * halfTrack;
        double rightLinear = linearVelocity + direction * robotAngularSpeed * halfTrack;

        apply_wheel_limits(
            leftLinear / WHEEL_RADIUS_M,
            rightLinear / WHEEL_RADIUS_M,
            output
        );
    } else {
        // Smooth trapezoidal in-place pivot around drive wheel axle (zero tire spin!)
        double minAngular =
            TURN_MIN_PIVOT_WHEEL_SPEED_RAD_S * (2.0 * WHEEL_RADIUS_M) / WHEEL_TRACK_M;
        double maxAngular =
            TURN_MAX_PIVOT_WHEEL_SPEED_RAD_S * (2.0 * WHEEL_RADIUS_M) / WHEEL_TRACK_M;

        double rampUpAngular = fmax(
            minAngular,
            controller->current_pivot_angular_rad_s +
                TURN_MAX_ANGULAR_ACCEL_RAD_S2 * dt_seconds
        );
        double brakeAngular =
            sqrt(2.0 * TURN_MAX_ANGULAR_DECEL_RAD_S2 * remainingAngle);

        double robotAngularSpeed = clamp_value(
            fmin(rampUpAngular, brakeAngular),
            minAngular,
            maxAngular
        );
        controller->current_pivot_angular_rad_s = robotAngularSpeed;

        double wheelAngularSpeed =
            robotAngularSpeed * WHEEL_TRACK_M / (2.0 * WHEEL_RADIUS_M);

        apply_wheel_limits(
            -direction * wheelAngularSpeed,
            direction * wheelAngularSpeed,
            output
        );
    }

    controller->state_elapsed_s += dt_seconds;

    return true;
}


// ==========================================
// UPDATE IN-PLACE LINE LOCK (NEVER CRAWLS OFF LINE!)
// ==========================================

static bool update_line_acquisition(
    TurnController *controller,
    const LineEstimateSet *lineEstimates,
    const LineControlCommand *lineCommand,
    double dt_seconds,
    TurnOutput *output
) {

    (void)lineCommand;

    bool frontValid =
        lineEstimates != NULL &&
        lineEstimates->rows[ROW_FRONT].valid &&
        !lineEstimates->rows[ROW_FRONT].ambiguous;

    bool middleValid =
        lineEstimates != NULL &&
        lineEstimates->rows[ROW_MIDDLE].valid &&
        !lineEstimates->rows[ROW_MIDDLE].ambiguous;

    bool rearValid =
        lineEstimates != NULL &&
        lineEstimates->rows[ROW_REAR].valid &&
        !lineEstimates->rows[ROW_REAR].ambiguous;

    double acceptTol = (controller->target_angle_rad >= 2.5)
        ? TURN_180_CAPTURE_TOLERANCE_MM + TURN_ACQUIRE_MEASUREMENT_EPSILON_MM
        : TURN_ACQUIRE_ACCEPT_TOLERANCE_MM + TURN_ACQUIRE_MEASUREMENT_EPSILON_MM;
    double consistencyTol = (controller->target_angle_rad >= 2.5)
        ? TURN_180_CAPTURE_TOLERANCE_MM + 1.0
        : TURN_ACQUIRE_ROW_CONSISTENCY_MM;

    bool centered = line_captured_cleanly(
        lineEstimates,
        acceptTol,
        consistencyTol
    );

    if (centered) {
        controller->centered_frames++;
    } else {
        controller->centered_frames = 0;
    }

    if (controller->centered_frames >= TURN_ACQUIRE_STABLE_FRAMES) {
        controller->state = TURN_STATE_COMPLETE;
        printf("LINE LOCK ACCEPTED IN-PLACE: stable=%d elapsed=%.0f ms\n",
               controller->centered_frames,
               controller->state_elapsed_s * 1000.0);
        set_zero_output(output);
        return true;
    }

    if (controller->state_elapsed_s * 1000.0 >= TURN_ACQUIRE_MAX_DURATION_MS) {
        if (!controller->failure_reported) {
            printf("LINE LOCK FAILED: reason=TIMEOUT elapsed=%.1f ms\n",
                   controller->state_elapsed_s * 1000.0);
            controller->failure_reported = true;
        }
        controller->state = TURN_STATE_FAILED;
        set_zero_output(output);
        return true;
    }

    // STRICTLY IN-PLACE (linearVelocity = 0.0):
    // Rotate gently until the sensor bar is centered on the outgoing black line.
    double angularVelocity = 0.0;
    double linearVelocity = 0.0;

    if (middleValid || frontValid || rearValid) {
        double error = middleValid
            ? lineEstimates->rows[ROW_MIDDLE].position_mm
            : (frontValid
                   ? lineEstimates->rows[ROW_FRONT].position_mm
                   : lineEstimates->rows[ROW_REAR].position_mm);

        angularVelocity = clamp_value(
            0.14 * error,
            -TURN_ACQUIRE_MAX_ANGULAR_RAD_S,
            TURN_ACQUIRE_MAX_ANGULAR_RAD_S
        );
        // Move forward slowly while line is visible to maintain contact
        linearVelocity = TURN_ACQUIRE_SEARCH_SPEED_M_S;
    } else {
        // Line lost: sweep with forward movement to search a wider area.
        // Phase 1: sweep in turn direction while moving forward
        // Phase 2: sweep reverse while moving forward
        // Phase 3: wider forward sweep
        double ms = controller->state_elapsed_s * 1000.0;
        double dir = (double)controller->direction;

        linearVelocity = TURN_ACQUIRE_SEARCH_SPEED_M_S;

        if (ms < TURN_ACQUIRE_SWEEP_PHASE1_MS) {
            angularVelocity = TURN_ACQUIRE_SWEEP_ANGULAR_RAD_S * dir;
        } else if (ms < TURN_ACQUIRE_SWEEP_PHASE1_MS + TURN_ACQUIRE_SWEEP_PHASE2_MS) {
            angularVelocity = -TURN_ACQUIRE_SWEEP_ANGULAR_RAD_S * dir;
        } else {
            angularVelocity = TURN_ACQUIRE_SWEEP_ANGULAR_RAD_S * dir;
        }
    }

    double halfTrack = WHEEL_TRACK_M / 2.0;
    double leftLinear = linearVelocity - angularVelocity * halfTrack;
    double rightLinear = linearVelocity + angularVelocity * halfTrack;

    double leftSpeed = leftLinear / WHEEL_RADIUS_M;
    double rightSpeed = rightLinear / WHEEL_RADIUS_M;

    apply_wheel_limits(leftSpeed, rightSpeed, output);

    controller->state_elapsed_s += dt_seconds;
    controller->diagnostic_elapsed_s += dt_seconds;

    if (controller->diagnostic_elapsed_s * 1000.0 >=
        TURN_ACQUIRE_DIAGNOSTIC_INTERVAL_MS) {
        printf("LINE LOCK: front=%.1f middle=%.1f fv=%d mv=%d w=%.2f v=%.3f stable=%d\n",
               frontValid ? lineEstimates->rows[ROW_FRONT].position_mm : 0.0,
               middleValid ? lineEstimates->rows[ROW_MIDDLE].position_mm : 0.0,
               frontValid ? 1 : 0, middleValid ? 1 : 0,
               angularVelocity, linearVelocity, controller->centered_frames);
        controller->diagnostic_elapsed_s = 0.0;
    }

    return true;
}


// ==========================================
// MAIN TURN UPDATE
// ==========================================

bool turn_controller_update(
    TurnController *controller,
    const RobotDevices *devices,
    const LineEstimateSet *lineEstimates,
    const LineControlCommand *lineCommand,
    double dt_seconds,
    TurnOutput *output
) {

    if (
        controller == NULL ||
        devices == NULL ||
        output == NULL ||
        !controller->initialized ||
        !isfinite(dt_seconds) ||
        dt_seconds <= 0.0
    ) {
        return false;
    }

    memset(output, 0, sizeof(*output));

    if (
        controller->state == TURN_STATE_BRAKING ||
        controller->state == TURN_STATE_PIVOTING ||
        controller->state == TURN_STATE_ACQUIRING_LINE
    ) {
        controller->total_elapsed_s += dt_seconds;

        if (controller->total_elapsed_s * 1000.0 >= TURN_MAX_DURATION_MS) {
            if (!controller->failure_reported) {
                printf("TURN FAILED: reason=GLOBAL_TIMEOUT state=%d\n",
                       controller->state);
                controller->failure_reported = true;
            }
            controller->state = TURN_STATE_FAILED;
        }
    }

    switch (controller->state) {

        case TURN_STATE_IDLE:
            set_zero_output(output);
            break;

        case TURN_STATE_BRAKING:
        {
            controller->state_elapsed_s += dt_seconds;

            // Controlled anti-lock deceleration ramp down to 0 m/s (prevents
            // wheel lockup, nose-dive skidding, and odometry blindness at dead ends!)
            if (controller->brake_linear_velocity_m_s > 0.0) {
                controller->brake_linear_velocity_m_s -=
                    TURN_BRAKE_DECEL_M_S2 * dt_seconds;
                if (controller->brake_linear_velocity_m_s < 0.0)
                    controller->brake_linear_velocity_m_s = 0.0;
            }

            if (controller->brake_linear_velocity_m_s > 0.0) {
                double brakeWheelRadS =
                    controller->brake_linear_velocity_m_s / WHEEL_RADIUS_M;
                apply_wheel_limits(brakeWheelRadS, brakeWheelRadS, output);
            } else {
                set_zero_output(output);
                controller->brake_zero_elapsed_s += dt_seconds;
            }

            double curLeft = robot_devices_get_left_encoder(devices);
            double curRight = robot_devices_get_right_encoder(devices);

            if (!isfinite(curLeft) || !isfinite(curRight)) {
                controller->state = TURN_STATE_FAILED;
                break;
            }

            bool wheelsStopped = false;
            if (controller->brake_prev_valid) {
                double leftVel = fabs(curLeft - controller->brake_prev_left) / dt_seconds;
                double rightVel = fabs(curRight - controller->brake_prev_right) / dt_seconds;
                wheelsStopped =
                    leftVel <= TURN_REST_ANGULAR_SPEED_RAD_S &&
                    rightVel <= TURN_REST_ANGULAR_SPEED_RAD_S;
            }

            controller->brake_prev_left = curLeft;
            controller->brake_prev_right = curRight;
            controller->brake_prev_valid = true;

            double elapsedMs = controller->state_elapsed_s * 1000.0;
            double zeroElapsedMs = controller->brake_zero_elapsed_s * 1000.0;
            bool brakeDone =
                (controller->brake_linear_velocity_m_s <= 0.0 &&
                 zeroElapsedMs >= TURN_BRAKE_DURATION_MS &&
                 wheelsStopped) ||
                (elapsedMs >= TURN_BRAKE_MAX_DURATION_MS);

            if (brakeDone) {
                controller->pivot_start_left = curLeft;
                controller->pivot_start_right = curRight;
                controller->gyro_integrated_angle_rad = 0.0;
                controller->using_imu = devices->hasGyro;
                controller->pivot_origin_captured = true;
                controller->current_pivot_angular_rad_s = 0.0;
                controller->state_elapsed_s = 0.0;
                controller->state = TURN_STATE_PIVOTING;
            }
            break;
        }

        case TURN_STATE_PIVOTING:
            update_pivot(controller, devices, lineEstimates, dt_seconds, output);
            break;

        case TURN_STATE_ACQUIRING_LINE:
            update_line_acquisition(
                controller,
                lineEstimates,
                lineCommand,
                dt_seconds,
                output
            );
            break;

        case TURN_STATE_COMPLETE:
        case TURN_STATE_FAILED:
            set_zero_output(output);
            break;

        default:
            controller->state = TURN_STATE_FAILED;
            set_zero_output(output);
            break;
    }

    output->state = controller->state;
    output->completed = (controller->state == TURN_STATE_COMPLETE);
    output->failed = (controller->state == TURN_STATE_FAILED);
    output->active =
        controller->state == TURN_STATE_BRAKING ||
        controller->state == TURN_STATE_PIVOTING ||
        controller->state == TURN_STATE_ACQUIRING_LINE;

    output->completed_angle_rad = controller->completed_angle_rad;
    output->remaining_angle_rad = fmax(
        0.0,
        controller->target_angle_rad - controller->completed_angle_rad
    );
    output->acquire_distance_mm = controller->acquire_distance_mm;

    return true;
}
