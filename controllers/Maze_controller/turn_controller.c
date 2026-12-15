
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
// CALCULATE PIVOT ANGLE
// ==========================================

static bool calculate_pivot_angle(
    const TurnController *controller,
    const RobotDevices *devices,
    double *angle
) {

    if (
        controller == NULL ||
        devices == NULL ||
        angle == NULL
    ) {
        return false;
    }


    double currentLeft =
        robot_devices_get_left_encoder(devices);

    double currentRight =
        robot_devices_get_right_encoder(devices);


    if (
        !isfinite(currentLeft) ||
        !isfinite(currentRight)
    ) {
        return false;
    }


    // Convert raw encoder movement
    // to forward-positive wheel movement.

    double leftDelta =
        (
            currentLeft -
            controller->pivot_start_left
        ) * LEFT_ENCODER_SIGN;


    double rightDelta =
        (
            currentRight -
            controller->pivot_start_right
        ) * RIGHT_ENCODER_SIGN;


    double leftProgress;

    double rightProgress;


    // ======================================
    // DETERMINE EXPECTED ROTATION SIGNS
    // ======================================

    if (
        controller->direction ==
        TURN_DIRECTION_LEFT
    ) {

        leftProgress = -leftDelta;

        rightProgress = rightDelta;
    }

    else {

        leftProgress = leftDelta;

        rightProgress = -rightDelta;
    }


    // ======================================
    // ENCODER DIRECTION VALIDATION
    // ======================================

    if (
        leftProgress < -TURN_ENCODER_TOLERANCE_RAD ||
        rightProgress < -TURN_ENCODER_TOLERANCE_RAD
    ) {

        return false;
    }


    if (leftProgress < 0.0)
        leftProgress = 0.0;

    if (rightProgress < 0.0)
        rightProgress = 0.0;


    // ======================================
    // CONVERT WHEEL ROTATION TO ROBOT ANGLE
    // ======================================

    *angle =
        (
            leftProgress +
            rightProgress
        ) * WHEEL_RADIUS_M /
        WHEEL_TRACK_M;


    return isfinite(*angle);
}


// ==========================================
// INITIALIZATION
// ==========================================

void turn_controller_init(
    TurnController *controller
) {

    if (controller == NULL)
        return;

    memset(
        controller,
        0,
        sizeof(*controller)
    );

    controller->state = TURN_STATE_IDLE;

    controller->initialized = true;
}


// ==========================================
// RESET
// ==========================================

void turn_controller_reset(
    TurnController *controller
) {

    if (controller == NULL)
        return;

    turn_controller_init(controller);
}


// ==========================================
// START TURN
// ==========================================

bool turn_controller_start(
    TurnController *controller,
    TurnDirection direction,
    double targetAngle_rad
) {

    if (
        controller == NULL ||
        !controller->initialized ||
        (
            direction != TURN_DIRECTION_LEFT &&
            direction != TURN_DIRECTION_RIGHT
        ) ||
        !isfinite(targetAngle_rad) ||
        targetAngle_rad <= 0.0 ||
        WHEEL_RADIUS_M <= 0.0 ||
        WHEEL_TRACK_M <= 0.0
    ) {

        return false;
    }


    // Do not interrupt an active turn.

    if (
        controller->state == TURN_STATE_BRAKING ||
        controller->state == TURN_STATE_PIVOTING ||
        controller->state == TURN_STATE_ACQUIRING_LINE
    ) {

        return false;
    }


    controller->direction = direction;

    controller->target_angle_rad =
        targetAngle_rad;

    controller->pivot_start_left = 0.0;

    controller->pivot_start_right = 0.0;

    controller->acquire_start_left = 0.0;

    controller->acquire_start_right = 0.0;

    controller->total_elapsed_s = 0.0;

    controller->state_elapsed_s = 0.0;

    controller->completed_angle_rad = 0.0;

    controller->acquire_distance_mm = 0.0;
    controller->diagnostic_elapsed_s = 0.0;

    controller->centered_frames = 0;

    controller->state = TURN_STATE_BRAKING;


    return true;
}


// ==========================================
// UPDATE PIVOT
// ==========================================

static bool update_pivot(
    TurnController *controller,
    const RobotDevices *devices,
    double dt_seconds,
    TurnOutput *output
) {

    double completedAngle = 0.0;


    if (
        !calculate_pivot_angle(
            controller,
            devices,
            &completedAngle
        )
    ) {

        controller->state = TURN_STATE_FAILED;

        set_zero_output(output);

        return false;
    }


    controller->completed_angle_rad =
        completedAngle;


    double remainingAngle =
        controller->target_angle_rad -
        completedAngle;


    if (remainingAngle < 0.0)
        remainingAngle = 0.0;


    // ======================================
    // ROTATION COMPLETED
    // ======================================

    if (
        remainingAngle <=
        TURN_ANGLE_TOLERANCE_RAD
    ) {

        double left =
            robot_devices_get_left_encoder(devices);

        double right =
            robot_devices_get_right_encoder(devices);


        if (
            !isfinite(left) ||
            !isfinite(right)
        ) {

            if (!controller->failure_reported) {
                printf("LINE ACQUISITION FAILED: reason=INVALID_ENCODER\n");
                controller->failure_reported = true;
            }

            controller->state =
                TURN_STATE_FAILED;

            set_zero_output(output);

            return false;
        }


        // Save acquisition starting positions.

        controller->acquire_start_left = left;

        controller->acquire_start_right = right;

        controller->state_elapsed_s = 0.0;

        controller->acquire_distance_mm = 0.0;

        controller->centered_frames = 0;

        controller->acquire_search_direction =
            (int)controller->direction;

        controller->state =
            TURN_STATE_ACQUIRING_LINE;


        set_zero_output(output);

        return true;
    }


    // ======================================
    // SELECT DECELERATING PIVOT SPEED
    // ======================================

    double angularAcceleration =
        TURN_MAX_ANGULAR_ACCEL_RAD_S2;


    double robotAngularSpeed =
        sqrt(
            2.0 *
            angularAcceleration *
            remainingAngle
        );


    double wheelAngularSpeed =
        robotAngularSpeed *
        WHEEL_TRACK_M /
        (2.0 * WHEEL_RADIUS_M);


    wheelAngularSpeed = clamp_value(
        wheelAngularSpeed,
        TURN_MIN_PIVOT_WHEEL_SPEED_RAD_S,
        TURN_MAX_PIVOT_WHEEL_SPEED_RAD_S
    );


    // ======================================
    // LEFT / RIGHT PIVOT COMMAND
    // ======================================

    double direction =
        (double)controller->direction;


    output->wheels.left_wheel_rad_s =
        -direction * wheelAngularSpeed;

    output->wheels.right_wheel_rad_s =
        direction * wheelAngularSpeed;

    output->wheels.saturated = false;


    controller->state_elapsed_s += dt_seconds;


    return true;
}


// ==========================================
// UPDATE LINE ACQUISITION
// ==========================================

static bool update_line_acquisition(
    TurnController *controller,
    const RobotDevices *devices,
    const LineEstimateSet *lineEstimates,
    const LineControlCommand *lineCommand,
    double dt_seconds,
    TurnOutput *output
) {

    double left =
        robot_devices_get_left_encoder(devices);

    double right =
        robot_devices_get_right_encoder(devices);


    if (
        !isfinite(left) ||
        !isfinite(right)
    ) {

        controller->state =
            TURN_STATE_FAILED;

        set_zero_output(output);

        return false;
    }


    // ======================================
    // CALCULATE SEARCH DISTANCE
    // ======================================

    double leftProgress =
        (
            left -
            controller->acquire_start_left
        ) * LEFT_ENCODER_SIGN;


    double rightProgress =
        (
            right -
            controller->acquire_start_right
        ) * RIGHT_ENCODER_SIGN;


    double radius_mm =
        WHEEL_RADIUS_M * 1000.0;


    controller->acquire_distance_mm =
        (
            leftProgress +
            rightProgress
        ) * radius_mm / 2.0;


    // ======================================
    // CHECK MIDDLE SENSOR ROW
    // ======================================

    bool middleValid =
        lineEstimates != NULL &&
        lineEstimates->rows[ROW_MIDDLE].valid &&
        !lineEstimates->rows[ROW_MIDDLE].ambiguous;

    bool frontValid =
        lineEstimates != NULL &&
        lineEstimates->rows[ROW_FRONT].valid &&
        !lineEstimates->rows[ROW_FRONT].ambiguous;


    bool centered = false;


    if (middleValid && frontValid) {

        centered =
            fabs(
                lineEstimates->rows[ROW_MIDDLE].position_mm
            ) <= TURN_ACQUIRE_ACCEPT_TOLERANCE_MM +
                TURN_ACQUIRE_MEASUREMENT_EPSILON_MM &&
            fabs(lineEstimates->rows[ROW_FRONT].position_mm) <=
                TURN_ACQUIRE_ACCEPT_TOLERANCE_MM +
                TURN_ACQUIRE_MEASUREMENT_EPSILON_MM &&
            fabs(lineEstimates->rows[ROW_FRONT].position_mm -
                 lineEstimates->rows[ROW_MIDDLE].position_mm) <=
                TURN_ACQUIRE_ROW_CONSISTENCY_MM +
                TURN_ACQUIRE_MEASUREMENT_EPSILON_MM;
    }


    if (centered) {

        controller->centered_frames++;

    } else {

        controller->centered_frames = 0;
    }


    // ======================================
    // LINE ACQUIRED
    // ======================================

    if (
        controller->centered_frames >=
        TURN_ACQUIRE_STABLE_FRAMES
    ) {

        controller->state =
            TURN_STATE_COMPLETE;

        printf("LINE ACQUISITION ACCEPTED: stable=%d distance=%.1f mm\n",
               controller->centered_frames,
               controller->acquire_distance_mm);

        set_zero_output(output);

        return true;
    }

    // Apply the limits only after evaluating the current sensor frame.  A
    // valid centered frame arriving on the final allowed millisecond must be
    // accepted rather than discarded by the timeout check.
    if (
        controller->acquire_distance_mm >= TURN_ACQUIRE_MAX_DISTANCE_MM ||
        controller->state_elapsed_s * 1000.0 >= TURN_ACQUIRE_MAX_DURATION_MS
    ) {
        if (!controller->failure_reported) {
            printf("LINE ACQUISITION FAILED: reason=%s distance=%.1f mm elapsed=%.1f ms\n",
                   controller->acquire_distance_mm >= TURN_ACQUIRE_MAX_DISTANCE_MM
                       ? "MAX_DISTANCE" : "TIMEOUT",
                   controller->acquire_distance_mm,
                   controller->state_elapsed_s * 1000.0);
            controller->failure_reported = true;
        }
        controller->state = TURN_STATE_FAILED;
        set_zero_output(output);
        return true;
    }


    // ======================================
    // CENTER ON THE SELECTED OUTGOING LINE
    // ======================================

    double linearVelocity = 0.0;
    double angularVelocity = 0.0;
    bool usableLineCommand =
        lineCommand != NULL &&
        lineCommand->valid &&
        isfinite(lineCommand->angular_velocity_rad_s);

    if (usableLineCommand) {
        /* Advance only after a single line cluster is visible.  The PD line
           controller steers the sensor rows back to the line; completion
           still requires both rows to be centered and aligned. */
        linearVelocity = TURN_ACQUIRE_SPEED_M_S;
        angularVelocity = clamp_value(
            lineCommand->angular_velocity_rad_s,
            -TURN_ACQUIRE_MAX_ANGULAR_RAD_S,
            TURN_ACQUIRE_MAX_ANGULAR_RAD_S);
    } else {
        /* Crawl only a bounded distance while searching.  The junction
           center is now the pivot point, but the outgoing stroke can still
           lie beyond the forward sensor row; a slow advance lets the first
           clean sensor cluster take over steering before the robot crosses
           the line. */
        linearVelocity = TURN_ACQUIRE_SPEED_M_S;

        double searchAngle =
            (rightProgress - leftProgress) * WHEEL_RADIUS_M /
            WHEEL_TRACK_M;
        if (searchAngle >= TURN_ACQUIRE_SEARCH_HALF_ANGLE_RAD)
            controller->acquire_search_direction = -1;
        else if (searchAngle <= -TURN_ACQUIRE_SEARCH_HALF_ANGLE_RAD)
            controller->acquire_search_direction = 1;

        angularVelocity =
            (double)controller->acquire_search_direction *
            TURN_ACQUIRE_SEARCH_ANGULAR_RAD_S;
    }


    // ======================================
    // CONVERT TO WHEEL SPEED
    // ======================================

    double leftLinear =
        linearVelocity -
        angularVelocity *
        WHEEL_TRACK_M / 2.0;


    double rightLinear =
        linearVelocity +
        angularVelocity *
        WHEEL_TRACK_M / 2.0;


    double leftSpeed =
        leftLinear / WHEEL_RADIUS_M;


    double rightSpeed =
        rightLinear / WHEEL_RADIUS_M;


    output->wheels.saturated = false;


    double maximum =
        fmax(
            fabs(leftSpeed),
            fabs(rightSpeed)
        );


    if (maximum > MAX_WHEEL_ANGULAR_SPEED) {

        double scale =
            MAX_WHEEL_ANGULAR_SPEED / maximum;

        leftSpeed *= scale;

        rightSpeed *= scale;

        output->wheels.saturated = true;
    }


    output->wheels.left_wheel_rad_s =
        leftSpeed;

    output->wheels.right_wheel_rad_s =
        rightSpeed;


    controller->state_elapsed_s += dt_seconds;
    controller->diagnostic_elapsed_s += dt_seconds;

    if (controller->diagnostic_elapsed_s * 1000.0 >=
        TURN_ACQUIRE_DIAGNOSTIC_INTERVAL_MS) {
        printf("ACQUISITION: front=%.1f middle=%.1f front_valid=%d "
               "middle_valid=%d lateral=%.1f angular=%.2f forward=%.3f "
               "stable=%d distance=%.1f\n",
               frontValid ? lineEstimates->rows[ROW_FRONT].position_mm : 0.0,
               middleValid ? lineEstimates->rows[ROW_MIDDLE].position_mm : 0.0,
               frontValid ? 1 : 0, middleValid ? 1 : 0,
               lineCommand != NULL && lineCommand->valid
                   ? lineCommand->lateral_error_mm : 0.0,
               angularVelocity, linearVelocity,
               controller->centered_frames,
               controller->acquire_distance_mm);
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


    memset(
        output,
        0,
        sizeof(*output)
    );


    // ======================================
    // GLOBAL TURN TIMEOUT
    // ======================================

    if (
        controller->state == TURN_STATE_BRAKING ||
        controller->state == TURN_STATE_PIVOTING ||
        controller->state == TURN_STATE_ACQUIRING_LINE
    ) {

        controller->total_elapsed_s +=
            dt_seconds;


        if (
            controller->total_elapsed_s * 1000.0 >=
            TURN_MAX_DURATION_MS
        ) {

            if (!controller->failure_reported) {
                printf("TURN FAILED: reason=GLOBAL_TIMEOUT state=%d\n",
                       controller->state);
                controller->failure_reported = true;
            }

            controller->state =
                TURN_STATE_FAILED;
        }
    }


    // ======================================
    // STATE MACHINE
    // ======================================

    switch (controller->state) {


        // ----------------------------------
        // IDLE
        // ----------------------------------

        case TURN_STATE_IDLE:

            set_zero_output(output);

            break;


        // ----------------------------------
        // BRAKING
        // ----------------------------------

        case TURN_STATE_BRAKING:

            set_zero_output(output);

            controller->state_elapsed_s +=
                dt_seconds;


            if (
                controller->state_elapsed_s * 1000.0 >=
                TURN_BRAKE_DURATION_MS
            ) {

                controller->pivot_start_left =
                    robot_devices_get_left_encoder(devices);

                controller->pivot_start_right =
                    robot_devices_get_right_encoder(devices);


                if (
                    !isfinite(controller->pivot_start_left) ||
                    !isfinite(controller->pivot_start_right)
                ) {

                    controller->state =
                        TURN_STATE_FAILED;

                } else {

                    controller->state_elapsed_s = 0.0;

                    controller->state =
                        TURN_STATE_PIVOTING;
                }
            }

            break;


        // ----------------------------------
        // PIVOT
        // ----------------------------------

        case TURN_STATE_PIVOTING:

            update_pivot(
                controller,
                devices,
                dt_seconds,
                output
            );

            break;


        // ----------------------------------
        // ACQUIRE LINE
        // ----------------------------------

        case TURN_STATE_ACQUIRING_LINE:

            update_line_acquisition(
                controller,
                devices,
                lineEstimates,
                lineCommand,
                dt_seconds,
                output
            );

            break;


        // ----------------------------------
        // COMPLETE
        // ----------------------------------

        case TURN_STATE_COMPLETE:

            set_zero_output(output);

            break;


        // ----------------------------------
        // FAILED
        // ----------------------------------

        case TURN_STATE_FAILED:

            set_zero_output(output);

            break;


        default:

            controller->state =
                TURN_STATE_FAILED;

            set_zero_output(output);

            break;
    }


    // ======================================
    // FINAL OUTPUT STATUS
    // ======================================

    output->state =
        controller->state;

    output->completed =
        controller->state == TURN_STATE_COMPLETE;

    output->failed =
        controller->state == TURN_STATE_FAILED;

    output->active =
        controller->state == TURN_STATE_BRAKING ||
        controller->state == TURN_STATE_PIVOTING ||
        controller->state == TURN_STATE_ACQUIRING_LINE;


    output->completed_angle_rad =
        controller->completed_angle_rad;


    output->remaining_angle_rad =
        fmax(
            0.0,
            controller->target_angle_rad -
            controller->completed_angle_rad
        );


    output->acquire_distance_mm =
        controller->acquire_distance_mm;


    return true;
}
