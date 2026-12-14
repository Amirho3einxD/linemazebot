
#include "route_executor.h"

#include <math.h>
#include <string.h>
#include <stddef.h>
#include <stdio.h>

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

    if (
        devices == NULL ||
        wheels == NULL
    ) {
        return false;
    }


    wheels->left_wheel_rad_s = 0.0;

    wheels->right_wheel_rad_s = 0.0;

    wheels->saturated = false;


    return motor_control_apply(
        devices,
        wheels
    );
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

    apply_stop(
        devices,
        &output->wheels
    );

    output->failed = true;

    output->state = ROUTE_STATE_FAILED;
}


// ==========================================
// INITIALIZE
// ==========================================

void route_executor_init(
    RouteExecutor *executor
) {

    if (executor == NULL)
        return;


    memset(
        executor,
        0,
        sizeof(*executor)
    );


    executor->state = ROUTE_STATE_IDLE;


    motion_planner_init(
        &executor->motionPlanner
    );


    turn_controller_init(
        &executor->turnController
    );


    executor->initialized = true;
}


// ==========================================
// RESET
// ==========================================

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
// START A NEW MOVEMENT DECISION
// ==========================================

bool route_executor_start(
    RouteExecutor *executor,
    const MazeSolverDecision *decision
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


    // A new decision may start only when
    // the previous movement has finished.

    if (
        executor->state != ROUTE_STATE_IDLE &&
        executor->state != ROUTE_STATE_ARRIVED
    ) {

        printf("ROUTE START REJECTED: reason=EXECUTOR_BUSY state=%s initialized=%d decision_valid=%d action=%s\n",
               route_executor_state_name(executor->state),
               executor->initialized ? 1 : 0,
               decision->valid ? 1 : 0,
               route_executor_action_name(decision->action));

        return false;
    }


    executor->activeDecision = *decision;


    motion_planner_reset(
        &executor->motionPlanner
    );

    turn_controller_reset(
        &executor->turnController
    );


    // ======================================
    // HANDLE TERMINAL DECISIONS
    // ======================================

    if (
        decision->action ==
        SOLVER_ACTION_FINISHED
    ) {

        executor->state =
            ROUTE_STATE_COMPLETE;

        return true;
    }


    if (
        decision->action ==
        SOLVER_ACTION_NEEDS_MAP_UPDATE
    ) {

        executor->state =
            ROUTE_STATE_WAITING_FOR_MAP;

        return true;
    }


    // ======================================
    // VALIDATE MOVEMENT ACTION
    // ======================================

    bool movementAction =
        decision->action ==
            SOLVER_ACTION_EXPLORE_NEW_EXIT ||
        decision->action ==
            SOLVER_ACTION_TRAVERSE_KNOWN_EDGE ||
        decision->action ==
            SOLVER_ACTION_BACKTRACK;


    if (!movementAction) {
        printf("ROUTE START REJECTED: reason=NOT_MOVEMENT_ACTION state=%s action=%s\n",
               route_executor_state_name(executor->state),
               route_executor_action_name(decision->action));
        return false;
    }


    // ======================================
    // STRAIGHT MOVEMENT
    // ======================================

    if (
        decision->relative_direction ==
        RELATIVE_STRAIGHT
    ) {

        executor->state =
            ROUTE_STATE_FOLLOWING_EDGE;

        return true;
    }


    // ======================================
    // SELECT TURN DIRECTION AND ANGLE
    // ======================================

    TurnDirection turnDirection;

    double targetAngle;


    switch (decision->relative_direction) {

        case RELATIVE_LEFT:

            turnDirection =
                TURN_DIRECTION_LEFT;

            targetAngle =
                MAZE_PI / 2.0;

            break;


        case RELATIVE_RIGHT:

            turnDirection =
                TURN_DIRECTION_RIGHT;

            targetAngle =
                MAZE_PI / 2.0;

            break;


        case RELATIVE_BACK:

            // A 180-degree pivot can be performed
            // in either direction.
            // Left is selected consistently.

            turnDirection =
                TURN_DIRECTION_LEFT;

            targetAngle =
                MAZE_PI;

            break;


        default:

            printf("ROUTE START REJECTED: reason=INVALID_RELATIVE_DIRECTION state=%s action=%s relative=%d\n",
                   route_executor_state_name(executor->state),
                   route_executor_action_name(decision->action),
                   decision->relative_direction);

            executor->state =
                ROUTE_STATE_FAILED;

            return false;
    }


    // ======================================
    // START TURN CONTROLLER
    // ======================================

    if (
        !turn_controller_start(
            &executor->turnController,
            turnDirection,
            targetAngle
        )
    ) {

        printf("ROUTE START REJECTED: reason=TURN_CONTROLLER_START_FAILED state=%s action=%s relative=%d\n",
               route_executor_state_name(executor->state),
               route_executor_action_name(decision->action),
               decision->relative_direction);

        executor->state =
            ROUTE_STATE_FAILED;

        return false;
    }


    executor->state =
        ROUTE_STATE_TURNING;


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


    memset(
        output,
        0,
        sizeof(*output)
    );


    // ======================================
    // STATE MACHINE
    // ======================================

    switch (executor->state) {


        // ----------------------------------
        // IDLE
        // ----------------------------------

        case ROUTE_STATE_IDLE:

            if (
                !apply_stop(
                    devices,
                    &output->wheels
                )
            ) {
                return false;
            }

            break;


        // ----------------------------------
        // TURNING
        // ----------------------------------

        case ROUTE_STATE_TURNING:
        {

            TurnOutput turnOutput = {0};


            bool turnUpdateValid =
                turn_controller_update(
                    &executor->turnController,
                    devices,
                    lineEstimates,
                    lineCommand,
                    dt_seconds,
                    &turnOutput
                );


            if (
                !turnUpdateValid ||
                turnOutput.failed
            ) {

                set_failed_state(
                    executor,
                    output,
                    devices
                );

                break;
            }


            output->wheels =
                turnOutput.wheels;


            if (
                !motor_control_apply(
                    devices,
                    &output->wheels
                )
            ) {

                set_failed_state(
                    executor,
                    output,
                    devices
                );

                break;
            }


            // ----------------------------------
            // TURN COMPLETED
            // ----------------------------------

            if (turnOutput.completed) {

                motion_planner_reset(
                    &executor->motionPlanner
                );

                turn_controller_reset(
                    &executor->turnController
                );

                executor->state =
                    ROUTE_STATE_FOLLOWING_EDGE;
            }

            break;
        }


        // ----------------------------------
        // FOLLOW CURRENT EDGE
        // ----------------------------------

        case ROUTE_STATE_FOLLOWING_EDGE:
        {

            // nextNodeConfirmed must be a one-cycle
            // confirmation generated for the NEXT node.

            if (nextNodeConfirmed) {

                if (
                    !apply_stop(
                        devices,
                        &output->wheels
                    )
                ) {

                    set_failed_state(
                        executor,
                        output,
                        devices
                    );

                    break;
                }


                motion_planner_reset(
                    &executor->motionPlanner
                );


                executor->state =
                    ROUTE_STATE_ARRIVED;


                output->edge_arrived = true;

                break;
            }


            // ----------------------------------
            // UPDATE MOTION PLANNER
            // ----------------------------------

            LineControlCommand noLine = {0};

            const LineControlCommand *activeLineCommand =
                lineCommand != NULL
                ? lineCommand
                : &noLine;


            MotionCommand motionCommand = {0};


            if (
                !motion_planner_update(
                    &executor->motionPlanner,
                    activeLineCommand,
                    dt_seconds,
                    &motionCommand
                )
            ) {

                set_failed_state(
                    executor,
                    output,
                    devices
                );

                break;
            }


            // ----------------------------------
            // UPDATE MOTORS
            // ----------------------------------

            if (
                !motor_control_update(
                    devices,
                    &motionCommand,
                    &output->wheels
                )
            ) {

                set_failed_state(
                    executor,
                    output,
                    devices
                );

                break;
            }


            output->line_tracking =
                motionCommand.line_tracking;
            output->target_linear_velocity_m_s =
                motionCommand.linear_velocity_m_s;
            output->target_angular_velocity_rad_s =
                motionCommand.angular_velocity_rad_s;


            break;
        }


        // ----------------------------------
        // ARRIVED AT NEXT NODE
        // ----------------------------------

        case ROUTE_STATE_ARRIVED:

            apply_stop(
                devices,
                &output->wheels
            );

            break;


        // ----------------------------------
        // NEEDS MORE MAP INFORMATION
        // ----------------------------------

        case ROUTE_STATE_WAITING_FOR_MAP:

            apply_stop(
                devices,
                &output->wheels
            );

            output->waiting_for_map = true;

            break;


        // ----------------------------------
        // ROUTE COMPLETED
        // ----------------------------------

        case ROUTE_STATE_COMPLETE:

            apply_stop(
                devices,
                &output->wheels
            );

            output->route_complete = true;

            break;


        // ----------------------------------
        // FAILED
        // ----------------------------------

        case ROUTE_STATE_FAILED:

            apply_stop(
                devices,
                &output->wheels
            );

            output->failed = true;

            break;


        default:

            set_failed_state(
                executor,
                output,
                devices
            );

            break;
    }


    output->state =
        executor->state;


    return executor->state != ROUTE_STATE_FAILED;
}
