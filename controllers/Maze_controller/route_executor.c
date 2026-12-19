#include "route_executor.h"
#include "navigation.h"

#include <math.h>
#include <string.h>
#include <stddef.h>
#include <stdio.h>


static double wrap_angle_pi(double angle) {

    while (angle > MAZE_PI)
        angle -= 2.0 * MAZE_PI;

    while (angle < -MAZE_PI)
        angle += 2.0 * MAZE_PI;

    return angle;
}


static double clamp_angle(double value, double lo, double hi) {

    if (value < lo)
        return lo;

    if (value > hi)
        return hi;

    return value;
}


static const char *route_executor_state_name(RouteExecutionState state) {
    switch (state) {
        case ROUTE_STATE_IDLE: return "IDLE";
        case ROUTE_STATE_TURNING: return "TURNING";
        case ROUTE_STATE_FOLLOWING_EDGE: return "FOLLOWING_EDGE";
        case ROUTE_STATE_ARRIVED: return "ARRIVED";
        case ROUTE_STATE_WAITING_FOR_MAP: return "WAITING_FOR_MAP";
        case ROUTE_STATE_COMPLETE: return "COMPLETE";
        case ROUTE_STATE_FAILED: return "FAILED";
        default: return "INVALID";
    }
}


static const char *route_executor_action_name(MazeSolverAction action) {
    switch (action) {
        case SOLVER_ACTION_EXPLORE_NEW_EXIT: return "EXPLORE_NEW_EXIT";
        case SOLVER_ACTION_TRAVERSE_KNOWN_EDGE: return "TRAVERSE_KNOWN_EDGE";
        case SOLVER_ACTION_BACKTRACK: return "BACKTRACK";
        case SOLVER_ACTION_FINISHED: return "FINISHED";
        case SOLVER_ACTION_NEEDS_MAP_UPDATE: return "NEEDS_MAP_UPDATE";
        default: return "NONE/INVALID";
    }
}


// ==========================================
// APPLY EMERGENCY STOP
// ==========================================

static bool apply_stop(
    const RobotDevices *devices,
    MotorWheelCommand *wheels
) {

    if (devices == NULL || wheels == NULL)
        return false;

    wheels->left_wheel_rad_s = 0.0;
    wheels->right_wheel_rad_s = 0.0;
    wheels->saturated = false;

    return motor_control_apply(devices, wheels);
}


// ==========================================
// MARK EXECUTOR AS FAILED
// ==========================================

static void set_failed_state(
    RouteExecutor *executor,
    RouteExecutionOutput *output,
    const RobotDevices *devices
) {

    executor->state = ROUTE_STATE_FAILED;
    apply_stop(devices, &output->wheels);
    output->failed = true;
    output->state = ROUTE_STATE_FAILED;
}


// ==========================================
// INITIALIZE, CONFIGURE, MARK ARRIVED, RESET
// ==========================================

void route_executor_init(
    RouteExecutor *executor
) {

    if (executor == NULL)
        return;

    memset(executor, 0, sizeof(*executor));
    executor->state = ROUTE_STATE_IDLE;
    motion_planner_init(&executor->motionPlanner);
    turn_controller_init(&executor->turnController);
    executor->initialized = true;
}


void route_executor_set_cruise_speed(
    RouteExecutor *executor,
    double cruiseSpeed_m_s
) {

    if (executor == NULL || !executor->initialized)
        return;

    motion_planner_set_cruise_speed(&executor->motionPlanner, cruiseSpeed_m_s);
}


bool route_executor_mark_arrived(
    RouteExecutor *executor
) {

    if (executor == NULL || !executor->initialized)
        return false;

    if (executor->state != ROUTE_STATE_FOLLOWING_EDGE)
        return false;

    executor->state = ROUTE_STATE_ARRIVED;
    return true;
}


void route_executor_reset(
    RouteExecutor *executor
) {

    if (executor == NULL)
        return;

    printf("ROUTE EXECUTOR RESET: reason=API_RESET state=%s\n",
           route_executor_state_name(executor->state));

    route_executor_init(executor);
}


// ==========================================
// INTERNAL START WITH HEADING & ARC RADIUS
// ==========================================

static bool start_internal(
    RouteExecutor *executor,
    const MazeSolverDecision *decision,
    bool useHeadingCorrection,
    double currentHeading_rad,
    double turnRadius_mm
) {

    if (executor == NULL) {
        printf("ROUTE START REJECTED: reason=NULL_EXECUTOR\n");
        return false;
    }
    if (decision == NULL) {
        printf("ROUTE START REJECTED: reason=NULL_DECISION state=%s\n",
               route_executor_state_name(executor->state));
        return false;
    }
    if (!executor->initialized) {
        printf("ROUTE START REJECTED: reason=EXECUTOR_NOT_READY state=%s\n",
               route_executor_state_name(executor->state));
        return false;
    }
    if (!decision->valid) {
        printf("ROUTE START REJECTED: reason=DECISION_INVALID state=%s action=%s\n",
               route_executor_state_name(executor->state),
               route_executor_action_name(decision->action));
        return false;
    }

    if (
        executor->state != ROUTE_STATE_IDLE &&
        executor->state != ROUTE_STATE_ARRIVED &&
        executor->state != ROUTE_STATE_COMPLETE
    ) {
        printf("ROUTE START REJECTED: reason=EXECUTOR_BUSY state=%s action=%s\n",
               route_executor_state_name(executor->state),
               route_executor_action_name(decision->action));
        return false;
    }

    executor->activeDecision = *decision;
    turn_controller_reset(&executor->turnController);

    if (decision->action == SOLVER_ACTION_FINISHED) {
        motion_planner_reset(&executor->motionPlanner);
        executor->state = ROUTE_STATE_COMPLETE;
        return true;
    }

    if (decision->action == SOLVER_ACTION_NEEDS_MAP_UPDATE) {
        motion_planner_reset(&executor->motionPlanner);
        executor->state = ROUTE_STATE_WAITING_FOR_MAP;
        return true;
    }

    bool movementAction =
        decision->action == SOLVER_ACTION_EXPLORE_NEW_EXIT ||
        decision->action == SOLVER_ACTION_TRAVERSE_KNOWN_EDGE ||
        decision->action == SOLVER_ACTION_BACKTRACK;

    if (!movementAction) {
        printf("ROUTE START REJECTED: reason=NOT_MOVEMENT_ACTION state=%s action=%s\n",
               route_executor_state_name(executor->state),
               route_executor_action_name(decision->action));
        return false;
    }

    // STRAIGHT through a junction: keep rolling continuously on the line!
    if (decision->relative_direction == RELATIVE_STRAIGHT) {
        executor->state = ROUTE_STATE_FOLLOWING_EDGE;
        return true;
    }

    double entryLinearVel_m_s =
        executor->motionPlanner.current_linear_velocity_m_s;
    motion_planner_reset(&executor->motionPlanner);

    TurnDirection turnDirection;
    double targetAngle;
    double appliedRadius = turnRadius_mm;
    double targetCardinalRad =
        navigation_cardinal_to_odom_rad(decision->absolute_direction);

    switch (decision->relative_direction) {

        case RELATIVE_LEFT:
            turnDirection = TURN_DIRECTION_LEFT;
            targetAngle = MAZE_PI / 2.0;
            if (useHeadingCorrection && isfinite(currentHeading_rad)) {
                double delta = wrap_angle_pi(targetCardinalRad - currentHeading_rad);
                if (delta <= 0.0)
                    delta += 2.0 * MAZE_PI;
                targetAngle = clamp_angle(
                    delta,
                    MAZE_PI / 2.0 - 0.35,
                    MAZE_PI / 2.0 + 0.35
                );
            }
            break;

        case RELATIVE_RIGHT:
            turnDirection = TURN_DIRECTION_RIGHT;
            targetAngle = MAZE_PI / 2.0;
            if (useHeadingCorrection && isfinite(currentHeading_rad)) {
                double delta = wrap_angle_pi(currentHeading_rad - targetCardinalRad);
                if (delta <= 0.0)
                    delta += 2.0 * MAZE_PI;
                targetAngle = clamp_angle(
                    delta,
                    MAZE_PI / 2.0 - 0.35,
                    MAZE_PI / 2.0 + 0.35
                );
            }
            break;

        case RELATIVE_BACK:
            // 180-deg turnaround is ALWAYS in-place (R = 0) so the axle stays on the line
            turnDirection = TURN_DIRECTION_LEFT;
            appliedRadius = 0.0;
            targetAngle = MAZE_PI;
            if (useHeadingCorrection && isfinite(currentHeading_rad)) {
                double delta = targetCardinalRad - currentHeading_rad;
                while (delta < 0.0)
                    delta += 2.0 * MAZE_PI;
                while (delta >= 2.0 * MAZE_PI)
                    delta -= 2.0 * MAZE_PI;
                targetAngle = clamp_angle(
                    delta,
                    MAZE_PI - 0.35,
                    MAZE_PI + 0.35
                );
            }
            break;

        default:
            printf("ROUTE START REJECTED: reason=INVALID_RELATIVE_DIRECTION relative=%d\n",
                   decision->relative_direction);
            executor->state = ROUTE_STATE_FAILED;
            return false;
    }

    if (!turn_controller_start_arc(
            &executor->turnController,
            turnDirection,
            targetAngle,
            appliedRadius)) {
        printf("ROUTE START REJECTED: reason=TURN_CONTROLLER_START_FAILED relative=%d\n",
               decision->relative_direction);
        executor->state = ROUTE_STATE_FAILED;
        return false;
    }

    turn_controller_set_entry_speed(&executor->turnController, entryLinearVel_m_s);

    executor->state = ROUTE_STATE_TURNING;

    return true;
}


bool route_executor_start(
    RouteExecutor *executor,
    const MazeSolverDecision *decision
) {

    return start_internal(executor, decision, false, 0.0, 0.0);
}


bool route_executor_start_with_heading(
    RouteExecutor *executor,
    const MazeSolverDecision *decision,
    double currentHeading_rad
) {

    return start_internal(executor, decision, true, currentHeading_rad, 0.0);
}


bool route_executor_start_turn_arc(
    RouteExecutor *executor,
    const MazeSolverDecision *decision,
    double currentHeading_rad,
    double turnRadius_mm
) {

    return start_internal(executor, decision, true, currentHeading_rad, turnRadius_mm);
}


bool route_executor_start_exact_turn(
    RouteExecutor *executor,
    const MazeSolverDecision *decision,
    TurnDirection turnDirection,
    double targetAngle_rad
) {

    if (
        executor == NULL ||
        decision == NULL ||
        !executor->initialized ||
        !decision->valid ||
        (turnDirection != TURN_DIRECTION_LEFT && turnDirection != TURN_DIRECTION_RIGHT) ||
        !isfinite(targetAngle_rad) ||
        targetAngle_rad <= 0.0
    ) {
        return false;
    }

    if (
        executor->state != ROUTE_STATE_IDLE &&
        executor->state != ROUTE_STATE_ARRIVED &&
        executor->state != ROUTE_STATE_COMPLETE
    ) {
        return false;
    }

    executor->activeDecision = *decision;
    turn_controller_reset(&executor->turnController);

    double entryLinearVel_m_s =
        executor->motionPlanner.current_linear_velocity_m_s;
    motion_planner_reset(&executor->motionPlanner);

    if (!turn_controller_start_arc(
            &executor->turnController,
            turnDirection,
            targetAngle_rad,
            0.0)) {
        executor->state = ROUTE_STATE_FAILED;
        return false;
    }

    turn_controller_set_entry_speed(&executor->turnController, entryLinearVel_m_s);
    executor->state = ROUTE_STATE_TURNING;
    return true;
}


// ==========================================
// UPDATE ROUTE EXECUTION
// ==========================================

bool route_executor_update(
    RouteExecutor *executor,
    const RobotDevices *devices,
    const LineEstimateSet *lineEstimates,
    const LineControlCommand *lineCommand,
    bool nextNodeConfirmed,
    double dt_seconds,
    RouteExecutionOutput *output
) {

    if (
        executor == NULL ||
        devices == NULL ||
        output == NULL ||
        !executor->initialized ||
        !isfinite(dt_seconds) ||
        dt_seconds <= 0.0
    ) {
        return false;
    }

    memset(output, 0, sizeof(*output));

    switch (executor->state) {

        case ROUTE_STATE_IDLE:
            if (!apply_stop(devices, &output->wheels))
                return false;
            break;

        case ROUTE_STATE_TURNING:
        {
            TurnOutput turnOutput = {0};

            bool turnUpdateValid = turn_controller_update(
                &executor->turnController,
                devices,
                lineEstimates,
                lineCommand,
                dt_seconds,
                &turnOutput
            );

            if (!turnUpdateValid || turnOutput.failed) {
                set_failed_state(executor, output, devices);
                break;
            }

            output->wheels = turnOutput.wheels;

            if (!motor_control_apply(devices, &output->wheels)) {
                set_failed_state(executor, output, devices);
                break;
            }

            if (turnOutput.completed) {
                bool wasArc = (executor->turnController.turn_radius_mm > 1.0);
                motion_planner_reset(&executor->motionPlanner);
                if (wasArc) {
                    // Hand off smoothly at gentle forward speed instead of halting to 0
                    executor->motionPlanner.current_linear_velocity_m_s =
                        MOTION_MIN_SPEED_M_S;
                }
                turn_controller_reset(&executor->turnController);
                executor->state = ROUTE_STATE_FOLLOWING_EDGE;
            }
            break;
        }

        case ROUTE_STATE_FOLLOWING_EDGE:
        {
            if (nextNodeConfirmed) {
                if (!apply_stop(devices, &output->wheels)) {
                    set_failed_state(executor, output, devices);
                    break;
                }
                motion_planner_reset(&executor->motionPlanner);
                executor->state = ROUTE_STATE_ARRIVED;
                output->edge_arrived = true;
                break;
            }

            LineControlCommand noLine = {0};
            const LineControlCommand *activeLineCommand =
                lineCommand != NULL ? lineCommand : &noLine;

            MotionCommand motionCommand = {0};

            if (!motion_planner_update(
                    &executor->motionPlanner,
                    activeLineCommand,
                    dt_seconds,
                    &motionCommand)) {
                set_failed_state(executor, output, devices);
                break;
            }

            if (!motor_control_update(devices, &motionCommand, &output->wheels)) {
                set_failed_state(executor, output, devices);
                break;
            }

            output->line_tracking = motionCommand.line_tracking;
            output->target_linear_velocity_m_s = motionCommand.linear_velocity_m_s;
            output->target_angular_velocity_rad_s = motionCommand.angular_velocity_rad_s;
            break;
        }

        case ROUTE_STATE_ARRIVED:
            apply_stop(devices, &output->wheels);
            break;

        case ROUTE_STATE_WAITING_FOR_MAP:
            apply_stop(devices, &output->wheels);
            output->waiting_for_map = true;
            break;

        case ROUTE_STATE_COMPLETE:
            apply_stop(devices, &output->wheels);
            output->route_complete = true;
            break;

        case ROUTE_STATE_FAILED:
            apply_stop(devices, &output->wheels);
            output->failed = true;
            break;

        default:
            set_failed_state(executor, output, devices);
            break;
    }

    output->state = executor->state;

    return executor->state != ROUTE_STATE_FAILED;
}
