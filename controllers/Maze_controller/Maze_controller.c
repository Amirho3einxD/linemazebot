/*
 * MAZE ROBOT MAIN CONTROLLER
 * Webots R2027a — 3x7 CNY70 IR Array + ICM-42688 (IM-621) 6-Axis IMU
 *
 * High-speed strictly on-line maze solver (4 cm wheels):
 * - 21 CNY70 infrared sensors (3 rows x 7 sensors, 10 mm pitch)
 * - ICM-42688 6-axis gyro + accelerometer with startup bias calibration
 * - High-speed 3-row fused PD + geometric heading-preview line follower
 * - Strict on-line axle centering with smooth distance-profiled braking
 * - Fast (~200 ms) closed-loop 90-deg / 180-deg in-place pivots ON the line
 * - Zero-overshoot dead-end stop + 180-deg turnaround ON the line
 * - Dual goal detection (solid finish pad + circular goal ring marker)
 * - Cycle-safe DFS exploration -> High-speed Dijkstra Speed-Run with pre-braking
 */

#include <stdio.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>

#include <webots/robot.h>

#include "config.h"
#include "robot_devices.h"
#include "sensors.h"
#include "line_estimator.h"
#include "intersection_detector.h"
#include "intersection_tracker.h"
#include "odometry.h"
#include "line_controller.h"
#include "motion_planner.h"
#include "motor_control.h"
#include "navigation.h"
#include "junction_analyzer.h"
#include "route_executor.h"


// ==========================================
// MAIN CONFIGURATION
// ==========================================

#define DEBUG_INTERVAL_STEPS 250


// ==========================================
// STATIC LARGE STATE (MCU STACK-SAFE)
// ==========================================

static Navigation g_navigation;


// ==========================================
// MATH HELPERS
// ==========================================

static double wrap_angle_pi(double angle) {

    while (angle > MAZE_PI)
        angle -= 2.0 * MAZE_PI;

    while (angle < -MAZE_PI)
        angle += 2.0 * MAZE_PI;

    return angle;
}


static double clamp_double(double value, double lo, double hi) {

    if (value < lo)
        return lo;

    if (value > hi)
        return hi;

    return value;
}


static double nearest_cardinal_rad(double heading_rad) {

    MazeDirection curCard = DIRECTION_EAST;
    if (navigation_heading_from_odom(heading_rad, &curCard)) {
        double cardRad = navigation_cardinal_to_odom_rad(curCard);
        if (fabs(wrap_angle_pi(cardRad - heading_rad)) <= 0.20) {
            return cardRad;
        }
    }
    return heading_rad;
}


static LineControlCommand build_heading_hold_command(
    double targetHeading_rad,
    double currentHeading_rad,
    double speedLimit_m_s
) {

    LineControlCommand cmd = {0};
    double headingError = wrap_angle_pi(targetHeading_rad - currentHeading_rad);

    cmd.valid = true;
    cmd.lateral_error_mm = 0.0;
    cmd.speed_limit_m_s = speedLimit_m_s;
    cmd.angular_velocity_rad_s = clamp_double(
        JUNCTION_HEADING_HOLD_KP * headingError,
        -3.5,
        3.5
    );

    return cmd;
}


// ==========================================
// SPEED-RUN LOOKAHEAD PRE-BRAKING HELPER
// ==========================================

static bool speed_run_next_junction_is_straight(
    const Navigation *nav,
    double currentHeading_rad
) {

    if (
        nav == NULL ||
        nav->mode != NAV_MODE_SPEED_RUN ||
        !nav->speed_route.valid
    ) {
        return false;
    }

    // route_step_index is the step currently being traversed.
    // Look at the CURRENT step's relative_direction to determine if
    // the upcoming junction decision is straight or a turn.
    const PathStep *curStep =
        &nav->speed_route.steps[nav->route_step_index];

    // If this step ends at a turn or back, we must brake before it.
    if (curStep->relative_direction == RELATIVE_BACK)
        return false;

    if (curStep->relative_direction == RELATIVE_LEFT ||
        curStep->relative_direction == RELATIVE_RIGHT)
        return false;

    // Straight: check if the node's stored heading matches our current heading
    const MazeNode *nextNode =
        maze_mapper_get_node(&nav->map, curStep->to_node);
    if (nextNode != NULL && nextNode->hasExitHeading[curStep->direction]) {
        double delta = wrap_angle_pi(
            nextNode->exitHeading_rad[curStep->direction] - currentHeading_rad
        );
        return fabs(delta) <= 0.35;
    }

    return curStep->relative_direction == RELATIVE_STRAIGHT;
}


static double compute_speed_run_speed_cap(
    const Navigation *nav,
    double traveledOnEdge_mm,
    double currentHeading_rad
) {

    if (
        nav == NULL ||
        nav->mode != NAV_MODE_SPEED_RUN ||
        !nav->speed_route.valid ||
        nav->route_step_index >= nav->speed_route.step_count
    ) {
        return 0.0; // No extra cap
    }

    // Distance from current axle position to the next junction node.
    double distToNextNode_mm =
        nav->speed_route.steps[nav->route_step_index].distance_mm -
        traveledOnEdge_mm;

    // Check whether the upcoming junction decision is straight or a turn.
    bool upcomingIsStraight = speed_run_next_junction_is_straight(nav, currentHeading_rad);

    // Target speed at the junction: straight = 1.10 m/s (safe but fast),
    // turn = 0.50 m/s (must slow to reliably detect and pivot).
    double vTarget = upcomingIsStraight
        ? MOTION_SPEED_RUN_STRAIGHT_M_S
        : MOTION_SPEED_RUN_JUNCTION_APPROACH_M_S;

    // Braking trigger point: must reach vTarget BEFORE arriving at the node.
    // Add generous safety margin for odometry drift and motor response lag.
    double brakeDist_mm =
        SENSOR_FRONT_OFFSET_FROM_AXLE_MM +
        JUNCTION_BRAKE_LEAD_MM +
        SPEED_RUN_BRAKE_SAFETY_MM;

    double distToTrigger_mm = distToNextNode_mm - brakeDist_mm;

    // If we're already at or past the braking point, force junction approach speed.
    if (distToTrigger_mm <= 0.0)
        return MOTION_SPEED_RUN_JUNCTION_APPROACH_M_S;

    // Physics: max speed we can carry now while still decelerating to vTarget
    // by the time we reach the trigger point. v^2 = v_target^2 + 2 * decel * dist
    double vAllowed = sqrt(
        vTarget * vTarget +
        2.0 * MOTION_MAX_DECEL_M_S2 * (distToTrigger_mm / 1000.0)
    );

    // Clamp between junction approach speed and straightaway max speed.
    double vMax = upcomingIsStraight
        ? MOTION_SPEED_RUN_STRAIGHT_M_S
        : MOTION_SPEED_RUN_CRUISE_M_S;

    return clamp_double(
        vAllowed,
        MOTION_SPEED_RUN_JUNCTION_APPROACH_M_S,
        vMax
    );
}


// ==========================================
// EMERGENCY MOTOR STOP
// ==========================================

static void emergency_stop(
    const RobotDevices *devices
) {

    if (devices == NULL)
        return;

    robot_devices_set_wheel_speeds(devices, 0.0, 0.0);
}


// ==========================================
// PRINT ROBOT STATUS
// ==========================================

static void print_robot_status(
    unsigned long step,
    const LineEstimateSet *line,
    const LineControlCommand *lineCommand,
    const MotionCommand *motion,
    const MotorWheelCommand *wheels,
    const RobotPose *pose,
    bool stopped
) {

    if (
        line == NULL ||
        lineCommand == NULL ||
        motion == NULL ||
        wheels == NULL ||
        pose == NULL
    ) {
        return;
    }

    double frontPosition =
        line->rows[ROW_FRONT].valid ? line->rows[ROW_FRONT].position_mm : 0.0;
    double middlePosition =
        line->rows[ROW_MIDDLE].valid ? line->rows[ROW_MIDDLE].position_mm : 0.0;
    double rearPosition =
        line->rows[ROW_REAR].valid ? line->rows[ROW_REAR].position_mm : 0.0;

    printf(
        "STEP=%lu | F=%+.1f M=%+.1f R=%+.1f | ERR=%+.1f | "
        "V=%.3f W=%+.3f | L=%+.2f R=%+.2f | X=%+.1f Y=%+.1f H=%+.2f | "
        "IMU=%d STOP=%d\n",
        step,
        frontPosition,
        middlePosition,
        rearPosition,
        lineCommand->lateral_error_mm,
        motion->linear_velocity_m_s,
        motion->angular_velocity_rad_s,
        wheels->left_wheel_rad_s,
        wheels->right_wheel_rad_s,
        pose->x_mm,
        pose->y_mm,
        pose->heading_rad,
        pose->using_imu_heading ? 1 : 0,
        stopped ? 1 : 0
    );
}


// ==========================================
// UNIFIED CONFIRMED NODE HANDLER
// ==========================================

typedef struct {
    double *previousNodeX_mm;
    double *previousNodeY_mm;
    double *previousNodeSignedDistance;
    double *previousNodeUnsignedDistance;
    bool *junctionLockoutActive;
    double *junctionLockoutStartDistance;
    int *junctionLockoutNormalFrames;
    double *markerDepartureDistance;
    bool *markerDepartureActive;
    bool *missionComplete;
    bool *holdForInspection;
    IntersectionTracker *intersectionTracker;
    LineController *lineController;
} NodeHandlerContext;

// ==========================================
// DISPATCH DECISION USING EXACT PHYSICAL EXIT ANGLES (90° & NON-90°)
// ==========================================

static bool dispatch_physical_decision(
    RouteExecutor *routeExecutor,
    const MazeNode *node,
    const MazeSolverDecision *decision,
    double currentHeading_rad,
    const JunctionAnalysis *junctionInfo,
    bool *wentStraightOut
) {

    if (wentStraightOut != NULL)
        *wentStraightOut = false;

    if (routeExecutor == NULL || decision == NULL)
        return false;

    // 1. If we already recorded the exact physical outgoing angle for this exit
    //    (e.g., backtracking or Speed-Run through a non-90° Y-junction / 45° diagonal),
    //    turn by the exact physical angle difference!
    if (node != NULL && node->hasExitHeading[decision->absolute_direction]) {
        double targetRad = node->exitHeading_rad[decision->absolute_direction];
        double delta = wrap_angle_pi(targetRad - currentHeading_rad);

        if (fabs(delta) <= 0.35) {
            MazeSolverDecision straightDec = *decision;
            straightDec.relative_direction = RELATIVE_STRAIGHT;
            if (wentStraightOut != NULL)
                *wentStraightOut = true;
            return route_executor_start_with_heading(
                routeExecutor,
                &straightDec,
                currentHeading_rad
            );
        }

        TurnDirection td = (delta >= 0.0) ? TURN_DIRECTION_LEFT : TURN_DIRECTION_RIGHT;
        double ang = fabs(delta);
        if (ang > MAZE_PI - 0.15)
            ang = MAZE_PI;
        return route_executor_start_exact_turn(routeExecutor, decision, td, ang);
    }

    // 2. Unexplored exit where cardinal math suggested STRAIGHT, but sensors proved
    //    there is NO straight line (non-90° Y-junction where the new arm is Left or Right!)
    if (
        decision->relative_direction == RELATIVE_STRAIGHT &&
        junctionInfo != NULL &&
        !junctionInfo->straight_evidence &&
        (junctionInfo->left_evidence || junctionInfo->right_evidence)
    ) {
        TurnDirection chosenDir = TURN_DIRECTION_LEFT;
        if (junctionInfo->left_evidence && !junctionInfo->right_evidence) {
            chosenDir = TURN_DIRECTION_LEFT;
        } else if (junctionInfo->right_evidence && !junctionInfo->left_evidence) {
            chosenDir = TURN_DIRECTION_RIGHT;
        } else if (node != NULL) {
            // Both L and R exist: pick whichever side (+60° vs -60°) is FARTHER
            // from any already-recorded known exit heading at this node!
            double leftCand = wrap_angle_pi(currentHeading_rad + 1.05);
            double rightCand = wrap_angle_pi(currentHeading_rad - 1.05);
            double minLeftSep = MAZE_PI;
            double minRightSep = MAZE_PI;
            for (int d = 0; d < 4; d++) {
                if (!node->hasExitHeading[d])
                    continue;
                double sl = fabs(wrap_angle_pi(leftCand - node->exitHeading_rad[d]));
                double sr = fabs(wrap_angle_pi(rightCand - node->exitHeading_rad[d]));
                if (sl < minLeftSep) minLeftSep = sl;
                if (sr < minRightSep) minRightSep = sr;
            }
            chosenDir = (minLeftSep >= minRightSep)
                ? TURN_DIRECTION_LEFT
                : TURN_DIRECTION_RIGHT;
        }
        return route_executor_start_exact_turn(
            routeExecutor,
            decision,
            chosenDir,
            MAZE_PI / 2.0
        );
    }

    // 3. Unexplored STRAIGHT while arriving on a non-90° diagonal (e.g., +45° into
    //    an EAST 0° corridor): turn by the angle difference ONLY when no straight line
    //    lies directly ahead and IMU confirms a true >= 29° diagonal offset!
    if (decision->relative_direction == RELATIVE_STRAIGHT) {
        double targetCardRad =
            navigation_cardinal_to_odom_rad(decision->absolute_direction);
        double cardDelta = wrap_angle_pi(targetCardRad - currentHeading_rad);
        bool straightConfirmedAhead =
            (junctionInfo != NULL && junctionInfo->straight_evidence);
        if (!straightConfirmedAhead && fabs(cardDelta) > 0.50) {
            TurnDirection td =
                (cardDelta >= 0.0) ? TURN_DIRECTION_LEFT : TURN_DIRECTION_RIGHT;
            return route_executor_start_exact_turn(
                routeExecutor,
                decision,
                td,
                fabs(cardDelta)
            );
        }
        if (wentStraightOut != NULL) {
            *wentStraightOut = true;
        }
    }

    // 4. Standard 90°/180° dispatch (with closed-loop capture for 30°-160° corners!)
    return route_executor_start_with_heading(
        routeExecutor,
        decision,
        currentHeading_rad
    );
}


static void handle_confirmed_node(
    Navigation *navigation,
    RouteExecutor *routeExecutor,
    const RobotDevices *devices,
    Odometry *odometry,
    const NavigationObservation *obs,
    double projectionAhead_mm,
    const JunctionAnalysis *junctionInfo,
    NodeHandlerContext *ctx
) {

    if (!route_executor_mark_arrived(routeExecutor)) {
        printf("ERROR: EDGE ARRIVAL HANDOFF FAILED (state=%d)\n", routeExecutor->state);
        *ctx->holdForInspection = true;
        emergency_stop(devices);
        return;
    }

    printf("NEXT NODE CONFIRMED at (%.1f, %.1f) heading=%d dist=%.1f mm\n",
           obs->x_mm, obs->y_mm, obs->heading, obs->distance_from_previous_mm);

    NavigationOutput navOut = {0};
    if (!navigation_update(navigation, obs, &navOut) || !navOut.valid) {
        printf("ERROR: NAVIGATION UPDATE FAILED (status=%d)\n", navOut.status);
        *ctx->holdForInspection = true;
        emergency_stop(devices);
        return;
    }

    // Record exact physical outgoing heading for the branch we just arrived from
    MazeDirection arrivalBackDir =
        (MazeDirection)(((int)navigation->current_heading + 2) % 4);
    maze_mapper_set_exit_heading(
        &navigation->map,
        navOut.current_node,
        arrivalBackDir,
        wrap_angle_pi(odometry->pose.heading_rad + MAZE_PI)
    );

    // Re-anchor wheel axle odometry on revisited nodes to zero out drift
    const MazeNode *canonicalNode =
        maze_mapper_get_node(&navigation->map, navOut.current_node);

    if (!navOut.new_node_created && canonicalNode != NULL) {
        double trueRad = odometry->pose.heading_rad;
        double correctedAxleX =
            canonicalNode->x_mm - projectionAhead_mm * cos(trueRad);
        double correctedAxleY =
            canonicalNode->y_mm - projectionAhead_mm * sin(trueRad);
        odometry_correct_position(odometry, correctedAxleX, correctedAxleY);
    }

    if (canonicalNode != NULL) {
        *ctx->previousNodeX_mm = canonicalNode->x_mm;
        *ctx->previousNodeY_mm = canonicalNode->y_mm;
    } else {
        *ctx->previousNodeX_mm = obs->x_mm;
        *ctx->previousNodeY_mm = obs->y_mm;
    }

    *ctx->previousNodeSignedDistance = odometry->pose.signed_distance_mm;
    *ctx->previousNodeUnsignedDistance = odometry->pose.distance_mm;

    printf("NODE REGISTERED: id=%u new=%d mode=%d status=%d goal_noted=%d\n",
           navOut.current_node,
           navOut.new_node_created ? 1 : 0,
           navigation->mode,
           navOut.status,
           navOut.goal_noted ? 1 : 0);

    if (navOut.goal_noted) {
        printf("*** GOAL DISCOVERED AT NODE %u (%.1f, %.1f) ***\n",
               navigation->goal_node, obs->x_mm, obs->y_mm);
    }

    switch (navOut.status) {

        case NAV_STATUS_DECISION_READY:
        {
            printf("SOLVER ACTION: action=%d abs=%d rel=%d target=%u\n",
                   navOut.decision.action,
                   navOut.decision.absolute_direction,
                   navOut.decision.relative_direction,
                   navOut.decision.target_node);

            // Strictly ON-LINE in-place pivots (R = 0.0) using exact physical angles!
            bool wentStraight = false;
            if (!dispatch_physical_decision(
                    routeExecutor,
                    canonicalNode,
                    &navOut.decision,
                    odometry->pose.heading_rad,
                    junctionInfo,
                    &wentStraight)) {
                printf("ERROR: ROUTE EXECUTOR START FAILED\n");
                *ctx->holdForInspection = true;
                emergency_stop(devices);
                return;
            }

            if (wentStraight) {
                maze_mapper_set_exit_heading(
                    &navigation->map,
                    navOut.current_node,
                    navOut.decision.absolute_direction,
                    odometry->pose.heading_rad
                );
                intersection_tracker_init(ctx->intersectionTracker);
                *ctx->junctionLockoutActive = true;
                *ctx->junctionLockoutStartDistance = odometry->pose.distance_mm;
                *ctx->junctionLockoutNormalFrames = 0;
                printf("JUNCTION DEPARTURE: STRAIGHT (continuous on-line)\n");
            }
            break;
        }

        case NAV_STATUS_COMPLETE:
            if (navigation->mode != NAV_MODE_SPEED_RUN && navigation->goal_found) {
                printf("\n============================================\n");
                printf(" EXPLORATION COMPLETE! NODES=%u EDGES=%u\n",
                       navigation->map.nodeCount, navigation->map.edgeCount);
                printf(" PLANNING OPTIMAL SPEED-RUN TO GOAL NODE %u\n",
                       navigation->goal_node);
                printf("============================================\n");

                if (navigation_plan_speed_run(
                        navigation,
                        navigation->goal_node,
                        PATH_COST_FASTEST_TIME)) {

                    const PathPlan *plan = navigation_get_route(navigation);
                    if (plan != NULL) {
                        printf("SPEED-RUN PLAN: steps=%u dist=%.1f mm est_time=%.2f s\n",
                               plan->step_count,
                               plan->total_distance_mm,
                               plan->estimated_time_s);
                    }

                    NavigationOutput speedOut = {0};
                    if (navigation_get_next_speed_run_decision(navigation, &speedOut) &&
                        speedOut.valid &&
                        speedOut.status == NAV_STATUS_DECISION_READY) {

                        route_executor_set_cruise_speed(
                            routeExecutor,
                            MOTION_SPEED_RUN_CRUISE_M_S
                        );

                        bool speedStraight = false;
                        if (dispatch_physical_decision(
                                routeExecutor,
                                canonicalNode,
                                &speedOut.decision,
                                odometry->pose.heading_rad,
                                junctionInfo,
                                &speedStraight)) {
                            intersection_tracker_init(ctx->intersectionTracker);
                            line_controller_reset(ctx->lineController);
                            *ctx->markerDepartureDistance = odometry->pose.distance_mm;
                            *ctx->markerDepartureActive = true;
                            printf("SPEED-RUN STARTED (cruise=%.2f m/s)\n",
                                   MOTION_SPEED_RUN_CRUISE_M_S);
                            return;
                        }
                    }
                }
                printf("WARNING: Speed-run launch failed; stopping after exploration.\n");
            }

            route_executor_start(routeExecutor, &navOut.decision);
            emergency_stop(devices);
            *ctx->missionComplete = true;
            printf("\n============================================\n");
            printf(" MAZE EXPLORATION COMPLETE — STOPPED\n");
            printf("============================================\n");
            break;

        case NAV_STATUS_GOAL_REACHED:
            if (navigation->mode != NAV_MODE_SPEED_RUN && navigation->goal_found) {
                printf("\n============================================\n");
                printf(" GOAL FOUND AT NODE %u! (explored %u nodes, %u edges)\n",
                       navigation->goal_node,
                       navigation->map.nodeCount,
                       navigation->map.edgeCount);
                printf(" PLANNING DIRECT ERROR-FREE RETURN TO START (node=%u)\n",
                       navigation->root_node);
                printf("============================================\n");

                if (navigation_plan_speed_run(
                        navigation,
                        navigation->root_node,
                        PATH_COST_FASTEST_TIME)) {

                    const PathPlan *plan = navigation_get_route(navigation);
                    if (plan != NULL) {
                        printf("DIRECT RETURN PLAN: steps=%u dist=%.1f mm est_time=%.2f s\n",
                               plan->step_count,
                               plan->total_distance_mm,
                               plan->estimated_time_s);
                    }

                    NavigationOutput returnOut = {0};
                    if (navigation_get_next_speed_run_decision(navigation, &returnOut) &&
                        returnOut.valid &&
                        returnOut.status == NAV_STATUS_DECISION_READY) {

                        route_executor_set_cruise_speed(
                            routeExecutor,
                            MOTION_SPEED_RUN_CRUISE_M_S
                        );

                        bool returnStraight = false;
                        if (dispatch_physical_decision(
                                routeExecutor,
                                canonicalNode,
                                &returnOut.decision,
                                odometry->pose.heading_rad,
                                junctionInfo,
                                &returnStraight)) {
                            intersection_tracker_init(ctx->intersectionTracker);
                            line_controller_reset(ctx->lineController);
                            *ctx->markerDepartureDistance = odometry->pose.distance_mm;
                            *ctx->markerDepartureActive = true;
                            printf("DIRECT RETURN STARTED (Goal -> Start, cruise=%.2f m/s)\n",
                                   MOTION_SPEED_RUN_CRUISE_M_S);
                            return;
                        }
                    }
                }
                printf("WARNING: Direct return launch failed; stopping at Goal.\n");
            }

            route_executor_start(routeExecutor, &navOut.decision);
            emergency_stop(devices);
            *ctx->missionComplete = true;
            printf("\n============================================\n");
            printf(" RETURNED TO START WITHOUT ERROR! MISSION COMPLETE (node=%u)\n",
                   navOut.current_node);
            printf("============================================\n");
            break;

        case NAV_STATUS_MAP_INCOMPLETE:
        case NAV_STATUS_ERROR:
        default:
            printf("ERROR: NAVIGATION HALTED (status=%d)\n", navOut.status);
            route_executor_reset(routeExecutor);
            emergency_stop(devices);
            *ctx->holdForInspection = true;
            break;
    }
}


// ==========================================
// MAIN
// ==========================================

int main(void) {

    wb_robot_init();
    setvbuf(stdout, NULL, _IONBF, 0);

    printf("\n");
    printf("============================================\n");
    printf("   HIGH-SPEED ON-LINE MAZE CONTROLLER       \n");
    printf("  4cm Wheels | 3x7 CNY70 | ICM-42688 IMU    \n");
    printf("============================================\n");

    double basicTimeStep = wb_robot_get_basic_time_step();
    if (fabs(basicTimeStep - (double)TIME_STEP_MS) > 0.001) {
        fprintf(
            stderr,
            "ERROR: Controller timestep mismatch. Controller=%d ms, World=%.3f ms\n",
            TIME_STEP_MS,
            basicTimeStep
        );
        wb_robot_cleanup();
        return 1;
    }

    const double dt_seconds = (double)TIME_STEP_MS / 1000.0;
    printf("Simulation timestep: %.1f ms\n", basicTimeStep);

    // --------------------------------------
    // Initialize hardware devices
    // --------------------------------------

    RobotDevices devices = {0};
    if (!robot_devices_init(&devices)) {
        fprintf(stderr, "ERROR: Robot device initialization failed.\n");
        wb_robot_cleanup();
        return 1;
    }

    printf("\nSynchronizing sensors, encoders and ICM-42688 IMU...\n");

    if (wb_robot_step(TIME_STEP_MS) == -1) {
        fprintf(stderr, "ERROR: Initial Webots synchronization failed.\n");
        wb_robot_cleanup();
        return 1;
    }

    if (!robot_devices_calibrate_imu(&devices, IMU_CALIBRATION_SAMPLES)) {
        fprintf(stderr, "ERROR: IMU calibration interrupted.\n");
        wb_robot_cleanup();
        return 1;
    }

    // --------------------------------------
    // Initialize processing and control modules
    // --------------------------------------

    SensorCalibration calibration = {0};
    SensorFrame sensorFrame = {0};
    sensors_calibration_init(&calibration);

    LineEstimateSet lineEstimates = {0};
    IntersectionObservation intersectionObservation = {0};
    IntersectionTracker intersectionTracker = {0};
    TrackedIntersectionEvent trackedEvent = {0};
    intersection_tracker_init(&intersectionTracker);

    JunctionAnalyzer junctionAnalyzer = {0};
    JunctionAnalysis junctionAnalysis = {0};
    junction_analyzer_init(&junctionAnalyzer);

    // Physical wheel axle starts at robot origin (0, 0) in world coordinates;
    // odometry and navigation share the same start reference so goal-distance
    // checks and node positions are consistent from the very first step.
    Odometry odometry = {0};
    if (!odometry_init(
            &odometry,
            &devices,
            INITIAL_POSE_X_MM,
            INITIAL_POSE_Y_MM,
            INITIAL_HEADING_RAD)) {
        fprintf(stderr, "ERROR: Odometry initialization failed.\n");
        emergency_stop(&devices);
        wb_robot_cleanup();
        return 1;
    }

    LineController lineController = {0};
    line_controller_init(&lineController);

    RouteExecutor routeExecutor = {0};
    route_executor_init(&routeExecutor);

    if (!navigation_init(
            &g_navigation,
            NAV_MODE_DFS_EXPLORATION,
            INITIAL_POSE_X_MM,
            INITIAL_POSE_Y_MM,
            DIRECTION_EAST)) {
        fprintf(stderr, "ERROR: Navigation initialization failed.\n");
        emergency_stop(&devices);
        wb_robot_cleanup();
        return 1;
    }

    maze_mapper_set_exit_heading(
        &g_navigation.map,
        g_navigation.root_node,
        DIRECTION_EAST,
        INITIAL_HEADING_RAD
    );

    printf("Navigation initialized. Real Start root node: %u\n",
           g_navigation.root_node);

    // --------------------------------------
    // Runtime state variables
    // --------------------------------------

    LineControlCommand lineCommand = {0};
    LineControlCommand lastValidLineCommand = {0};
    MotionCommand motionCommand = {0};
    MotorWheelCommand wheelCommand = {0};

    bool holdForInspection = false;
    bool missionComplete = false;
    bool scanningJunction = false;

    double previousNodeX_mm = INITIAL_POSE_X_MM;
    double previousNodeY_mm = INITIAL_POSE_Y_MM;
    double previousNodeSignedDistance = 0.0;
    double previousNodeUnsignedDistance = 0.0;

    RouteExecutionState lastRouteState = routeExecutor.state;
    TurnState lastTurnState = routeExecutor.turnController.state;
    bool routeFailureLogged = false;

    bool lineRecoveryActive = false;
    double lineRecoveryStartDistance = 0.0;
    double lineRecoveryElapsedSeconds = 0.0;
    int lineRecoveryValidFrames = 0;
    double lineRecoveryInitialDirection = 1.0;

    // Aggressive line search: move forward while sweeping to re-acquire
    // the line after losing it during speed-run return.
    bool lineSearchActive = false;
    double lineSearchStartDistance = 0.0;
    double lineSearchElapsedSeconds = 0.0;
    double lineSearchDirection = 1.0;

    bool junctionLockoutActive = false;
    double junctionLockoutStartDistance = 0.0;
    int junctionLockoutNormalFrames = 0;
    double markerDepartureDistance = 0.0;
    bool markerDepartureActive = true;

    // Live red-ring halo detector (uses adaptive calibration.liveWhiteRef)
    int ringHaloFrames = 0;
    double lastRingHaloDist_mm = -10000.0;

    // Straight line-gap bridging vs real dead-end probe state
    bool probingGap = false;
    double gapProbeStartDist = 0.0;
    double gapProbeHeading = 0.0;
    int gapReacquireFrames = 0;

    // Live line-width estimator (adapts confirm frames & speed for 5-10mm thin lines)
    double smoothedLineWidthSensors = 2.6;

    int straightCorridorFrames = 0;
    unsigned long stepCounter = 0;

    NodeHandlerContext nodeCtx = {
        .previousNodeX_mm = &previousNodeX_mm,
        .previousNodeY_mm = &previousNodeY_mm,
        .previousNodeSignedDistance = &previousNodeSignedDistance,
        .previousNodeUnsignedDistance = &previousNodeUnsignedDistance,
        .junctionLockoutActive = &junctionLockoutActive,
        .junctionLockoutStartDistance = &junctionLockoutStartDistance,
        .junctionLockoutNormalFrames = &junctionLockoutNormalFrames,
        .markerDepartureDistance = &markerDepartureDistance,
        .markerDepartureActive = &markerDepartureActive,
        .missionComplete = &missionComplete,
        .holdForInspection = &holdForInspection,
        .intersectionTracker = &intersectionTracker,
        .lineController = &lineController
    };

    MazeSolverDecision initialDeparture = {0};
    if (maze_solver_build_direction_decision(
            &initialDeparture,
            SOLVER_ACTION_EXPLORE_NEW_EXIT,
            DIRECTION_EAST,
            DIRECTION_EAST,
            -1,
            false,
            UINT16_MAX)) {
        route_executor_start(&routeExecutor, &initialDeparture);
    }

    printf("\n============================================\n");
    printf(" ALL INITIALIZATION COMPLETED — RUNNING\n");
    printf(" Explore: %.2f m/s | Speed-Run: %.2f m/s | Wheel D: %.1f cm\n",
           MOTION_CRUISE_SPEED_M_S,
           MOTION_SPEED_RUN_CRUISE_M_S,
           WHEEL_RADIUS_M * 200.0);
    printf("============================================\n");

    // ======================================
    // MAIN CONTROL LOOP
    // ======================================

    while (wb_robot_step(TIME_STEP_MS) != -1) {

        stepCounter++;

        // 1. Update odometry (encoders + ICM-42688 gyro)
        if (!odometry_update(&odometry, &devices, dt_seconds)) {
            fprintf(stderr, "WARNING: Odometry update failed.\n");
        }

        // 2. Read 21 CNY70 IR sensors
        (void)sensors_read_frame(&devices, &calibration, &sensorFrame);

        // 3. Estimate line position for all three rows
        bool lineAvailable = line_estimator_process(&sensorFrame, &lineEstimates);

        // 4. Detect intersection / line-loss pattern
        bool observationAvailable = intersection_detector_process(
            &sensorFrame,
            &lineEstimates,
            &intersectionObservation
        );

        if (missionComplete || holdForInspection) {
            emergency_stop(&devices);
            if (stepCounter % DEBUG_INTERVAL_STEPS == 0) {
                print_robot_status(
                    stepCounter,
                    &lineEstimates,
                    &lineCommand,
                    &motionCommand,
                    &wheelCommand,
                    &odometry.pose,
                    true
                );
            }
            continue;
        }

        bool turnActive =
            routeExecutor.state == ROUTE_STATE_TURNING ||
            routeExecutor.turnController.state == TURN_STATE_BRAKING ||
            routeExecutor.turnController.state == TURN_STATE_PIVOTING ||
            routeExecutor.turnController.state == TURN_STATE_ACQUIRING_LINE;

        bool insideMarkerZone =
            markerDepartureActive &&
            (odometry.pose.distance_mm - markerDepartureDistance) <
                MARKER_ZONE_CLEARANCE_MM;
        if (markerDepartureActive && !turnActive && !insideMarkerZone) {
            markerDepartureActive = false;
        }

        line_controller_set_rear_fallback(&lineController, !insideMarkerZone);

        // 4B. Detect symmetric red Goal ring halo (Sibil.wbt) relative to adaptive white floor
        if (
            observationAvailable &&
            !turnActive &&
            !scanningJunction &&
            !insideMarkerZone
        ) {
            double whiteBase = calibration.liveWhiteRef;
            double haloCeil = whiteBase - RING_HALO_DROP_MIN_RAW;
            double haloFloor = whiteBase - RING_HALO_DROP_MAX_RAW;
            bool haloHitThisStep = false;
            for (int r = ROW_FRONT; r <= ROW_MIDDLE; r++) {
                if (sensorFrame.valid[r][0] && sensorFrame.valid[r][1] &&
                    sensorFrame.valid[r][5] && sensorFrame.valid[r][6]) {
                    double r0 = sensorFrame.raw[r][0];
                    double r1 = sensorFrame.raw[r][1];
                    double r5 = sensorFrame.raw[r][5];
                    double r6 = sensorFrame.raw[r][6];

                    bool rightHalo =
                        (r0 <= haloCeil && r0 >= haloFloor) ||
                        (r1 <= haloCeil && r1 >= haloFloor);
                    bool leftHalo =
                        (r5 <= haloCeil && r5 >= haloFloor) ||
                        (r6 <= haloCeil && r6 >= haloFloor);

                    if (rightHalo && leftHalo) {
                        haloHitThisStep = true;
                    }
                }
            }

            if (haloHitThisStep) {
                ringHaloFrames++;
                if (ringHaloFrames >= 2) {
                    lastRingHaloDist_mm = odometry.pose.distance_mm;
                }
            } else {
                ringHaloFrames = 0;
            }
        }

        // 4C. Live line-width adaptation (5-10mm thin lines vs 15-25mm wide lines)
        if (
            observationAvailable &&
            !turnActive &&
            !scanningJunction &&
            !probingGap &&
            !insideMarkerZone &&
            intersectionObservation.pattern == PATTERN_NORMAL_LINE &&
            intersectionObservation.activeCount[ROW_MIDDLE] >= 1 &&
            intersectionObservation.activeCount[ROW_MIDDLE] <= 3
        ) {
            double wNow = (double)intersectionObservation.activeCount[ROW_MIDDLE];
            smoothedLineWidthSensors = 0.92 * smoothedLineWidthSensors + 0.08 * wNow;
        }
        bool thinLineMode = (smoothedLineWidthSensors < 2.15);
        intersection_tracker_set_branch_confirm_frames(
            &intersectionTracker,
            thinLineMode ? BRANCH_CONFIRM_THIN_FRAMES : BRANCH_CONFIRM_FRAMES
        );
        junction_analyzer_set_min_row_hits(
            &junctionAnalyzer,
            thinLineMode ? JUNCTION_MIN_ROW_HITS_THIN : JUNCTION_MIN_ROW_HITS
        );

        // 5. Update post-junction lockout clearance
        if (
            junctionLockoutActive &&
            observationAvailable &&
            (odometry.pose.distance_mm - junctionLockoutStartDistance) >=
                JUNCTION_CLEARANCE_DISTANCE_MM
        ) {
            if (
                intersectionObservation.pattern == PATTERN_NORMAL_LINE &&
                !intersectionObservation.possibleIntersection &&
                !intersectionObservation.lineLost
            ) {
                junctionLockoutNormalFrames++;
            } else {
                junctionLockoutNormalFrames = 0;
            }

            if (junctionLockoutNormalFrames >= JUNCTION_REARM_NORMAL_FRAMES) {
                junctionLockoutActive = false;
                intersection_tracker_init(&intersectionTracker);
            }
        }

        // 6. Compute 3-row fused PD + geometric preview line control
        lineCommand.valid = false;
        if (lineAvailable) {
            // Feed current speed for speed-dependent KP scaling (tighter tracking at high speed)
            line_controller_set_speed(
                &lineController,
                odometry.pose.linear_velocity_mm_s / 1000.0
            );
            line_controller_update(
                &lineController,
                &lineEstimates,
                dt_seconds,
                &lineCommand
            );
            if (lineCommand.valid && !scanningJunction) {
                lastValidLineCommand = lineCommand;
            }
        }

        // 7. Track confirmed branch or dead-end events
        bool nodeHandledThisStep = false;

        if (
            observationAvailable &&
            routeExecutor.state == ROUTE_STATE_FOLLOWING_EDGE &&
            !turnActive &&
            !insideMarkerZone &&
            !junctionLockoutActive &&
            !scanningJunction &&
            !probingGap &&
            !lineRecoveryActive
        ) {
            bool trackerUpdated = intersection_tracker_update(
                &intersectionTracker,
                &intersectionObservation,
                &trackedEvent
            );

            if (trackerUpdated && trackedEvent.newlyDetected) {

                if (trackedEvent.type == EVENT_BRANCH_CANDIDATE) {
                    // Reject single-row outer-edge graze while actively sweeping a tight
                    // smooth curve (e.g., R=260 mm 180-deg hairpin on 20-25 mm lines).
                    bool tightCurveGraze =
                        fabs(odometry.pose.angular_velocity_rad_s) > 2.0 &&
                        !intersectionObservation.widePattern &&
                        !intersectionObservation.multipleClusters &&
                        !(intersectionObservation.leftActivity &&
                          intersectionObservation.rightActivity) &&
                        !(intersectionObservation.activeCount[ROW_FRONT] >= 4 &&
                          intersectionObservation.activeCount[ROW_MIDDLE] >= 4);

                    if (tightCurveGraze) {
                        intersection_tracker_init(&intersectionTracker);
                    } else {
                        double lockHeading = nearest_cardinal_rad(odometry.pose.heading_rad);
                        junction_analyzer_begin(
                            &junctionAnalyzer,
                            odometry.pose.distance_mm,
                            lockHeading
                        );
                        scanningJunction = true;
                        straightCorridorFrames = 0;
                        printf("\nJUNCTION CONFIRMED at d=%.1f mm; centering axle on line...\n",
                               odometry.pose.distance_mm);
                    }
                } else if (trackedEvent.type == EVENT_LINE_LOST) {
                    bool wasCentered =
                        !lastValidLineCommand.valid ||
                        fabs(lastValidLineCommand.lateral_error_mm) <=
                            DEAD_END_MAX_LATERAL_ERROR_MM;

                    if (wasCentered) {
                        double trueRad = odometry.pose.heading_rad;
                        double proj = DEAD_END_TIP_PROJECTION_MM;
                        double nodeX = odometry.pose.x_mm + proj * cos(trueRad);
                        double nodeY = odometry.pose.y_mm + proj * sin(trueRad);
                        double distFromStart = hypot(
                            nodeX - INITIAL_POSE_X_MM,
                            nodeY - INITIAL_POSE_Y_MM
                        );
                        bool redRingGoal =
                            (odometry.pose.distance_mm - lastRingHaloDist_mm) <=
                                RING_HALO_TO_DEADEND_MAX_MM &&
                            distFromStart >= GOAL_MIN_DISTANCE_FROM_START_MM;

                        if (redRingGoal) {
                            // Red-ring Goal in Sibil.wbt: confirm immediately!
                            MazeDirection heading = DIRECTION_EAST;
                            if (navigation_heading_from_odom(trueRad, &heading)) {
                                double edgeDist =
                                    (odometry.pose.distance_mm - previousNodeUnsignedDistance) + proj;
                                if (edgeDist < 50.0) {
                                    edgeDist = hypot(nodeX - previousNodeX_mm, nodeY - previousNodeY_mm);
                                }
                                markerDepartureActive = true;
                                markerDepartureDistance = odometry.pose.distance_mm;
                                printf("\nGOAL RED-RING DETECTED ON-LINE at d=%.1f mm; 180-deg return!\n",
                                       odometry.pose.distance_mm);

                                NavigationObservation no = {0};
                                no.node_confirmed = true;
                                no.x_mm = nodeX;
                                no.y_mm = nodeY;
                                no.heading = heading;
                                for (int d = 0; d < 4; d++) no.exits[d] = EXIT_BLOCKED;
                                MazeDirection backExit =
                                    maze_mapper_relative_to_absolute(heading, RELATIVE_BACK);
                                no.exits[backExit] = EXIT_OPEN;
                                no.distance_from_previous_mm = edgeDist;
                                no.goal_detected = true;

                                handle_confirmed_node(
                                    &g_navigation,
                                    &routeExecutor,
                                    &devices,
                                    &odometry,
                                    &no,
                                    proj,
                                    NULL,
                                    &nodeCtx
                                );
                                nodeHandledThisStep = true;
                            }
                        } else {
                            // Enter straight Gap-Bridge / Dead-End Probe:
                            // Bridges 20-65 mm intentional Line Gaps seamlessly; confirms
                            // real Dead End after 78 mm while axle is STILL on the line!
                            probingGap = true;
                            gapProbeStartDist = odometry.pose.distance_mm;
                            gapProbeHeading = trueRad;
                            gapReacquireFrames = 0;
                            straightCorridorFrames = 0;
                        }
                    } else {
                        // Slipped off side: rotate strictly in place back onto line
                        lineRecoveryActive = true;
                        lineRecoveryStartDistance = odometry.pose.distance_mm;
                        lineRecoveryElapsedSeconds = 0.0;
                        lineRecoveryValidFrames = 0;
                        lineRecoveryInitialDirection =
                            lastValidLineCommand.lateral_error_mm >= 0.0 ? 1.0 : -1.0;
                        intersection_tracker_init(&intersectionTracker);
                        printf("\nOFF-SIDE LINE LOSS (err=%.1f mm); in-place line re-lock\n",
                               lastValidLineCommand.lateral_error_mm);
                    }
                }
            }
        }

        // 7B. Handle active Line-Gap Bridge vs Dead-End Confirmation Probe
        if (probingGap && observationAvailable && !nodeHandledThisStep) {
            double probedDist = odometry.pose.distance_mm - gapProbeStartDist;

            if (intersectionObservation.possibleIntersection) {
                // Re-entered directly into a junction/pad across the gap
                probingGap = false;
                intersection_tracker_init(&intersectionTracker);
            } else {
                bool lineSeenAcrossGap =
                    (intersectionObservation.activeCount[ROW_FRONT] >= 1 &&
                     intersectionObservation.activeCount[ROW_FRONT] <= 4) ||
                    (intersectionObservation.activeCount[ROW_MIDDLE] >= 1 &&
                     intersectionObservation.activeCount[ROW_MIDDLE] <= 4);

                if (lineSeenAcrossGap) {
                    gapReacquireFrames++;
                } else {
                    gapReacquireFrames = 0;
                }

                if (gapReacquireFrames >= GAP_REACQUIRE_FRAMES) {
                    probingGap = false;
                    intersection_tracker_init(&intersectionTracker);
                    line_controller_reset(&lineController);
                    printf("\nLINE GAP BRIDGED cleanly (gap=%.1f mm) — continuing!\n",
                           probedDist);
                } else if (probedDist >= GAP_MAX_BRIDGE_MM) {
                    probingGap = false;
                    MazeDirection heading = DIRECTION_EAST;
                    if (navigation_heading_from_odom(odometry.pose.heading_rad, &heading)) {
                        double trueRad = odometry.pose.heading_rad;
                        double proj = fmax(12.0, DEAD_END_TIP_PROJECTION_MM - probedDist);
                        double nodeX = odometry.pose.x_mm + proj * cos(trueRad);
                        double nodeY = odometry.pose.y_mm + proj * sin(trueRad);
                        double edgeDist =
                            (odometry.pose.distance_mm - previousNodeUnsignedDistance) + proj;
                        if (edgeDist < 50.0) {
                            edgeDist = hypot(nodeX - previousNodeX_mm, nodeY - previousNodeY_mm);
                        }

                        printf("\nDEAD END ON-LINE at d=%.1f mm (probed %.1f mm); 180-deg pivot!\n",
                               odometry.pose.distance_mm, probedDist);

                        NavigationObservation no = {0};
                        no.node_confirmed = true;
                        no.x_mm = nodeX;
                        no.y_mm = nodeY;
                        no.heading = heading;
                        for (int d = 0; d < 4; d++) no.exits[d] = EXIT_BLOCKED;
                        MazeDirection backExit =
                            maze_mapper_relative_to_absolute(heading, RELATIVE_BACK);
                        no.exits[backExit] = EXIT_OPEN;
                        no.distance_from_previous_mm = edgeDist;
                        no.goal_detected = false;

                        handle_confirmed_node(
                            &g_navigation,
                            &routeExecutor,
                            &devices,
                            &odometry,
                            &no,
                            proj,
                            NULL,
                            &nodeCtx
                        );
                        nodeHandledThisStep = true;
                    }
                }
            }
        }

        // 7C. Speed-run straight-through junction detection.
        // During speed-run, the robot may pass straight through junctions without
        // a branch being detected. Track distance traveled and force node
        // confirmation when we reach the expected next node, keeping navigation
        // state in sync with the speed-run route.
        if (
            g_navigation.mode == NAV_MODE_SPEED_RUN &&
            g_navigation.speed_route.valid &&
            g_navigation.route_step_index < g_navigation.speed_route.step_count &&
            routeExecutor.state == ROUTE_STATE_FOLLOWING_EDGE &&
            !turnActive &&
            !insideMarkerZone &&
            !junctionLockoutActive &&
            !scanningJunction &&
            !probingGap &&
            !lineRecoveryActive &&
            !nodeHandledThisStep
        ) {
            const PathStep *step =
                &g_navigation.speed_route.steps[g_navigation.route_step_index];
            double traveled =
                odometry.pose.distance_mm - previousNodeUnsignedDistance;
            double expectedDist = step->distance_mm - 40.0;  // 40mm tolerance

            if (traveled >= expectedDist && expectedDist > 0.0) {
                NavigationObservation no = {0};
                no.node_confirmed = true;
                no.x_mm = odometry.pose.x_mm;
                no.y_mm = odometry.pose.y_mm;
                no.heading = g_navigation.current_heading;
                for (int d = 0; d < 4; d++)
                    no.exits[d] = EXIT_BLOCKED;
                MazeDirection backExit =
                    maze_mapper_relative_to_absolute(g_navigation.current_heading,
                                                     RELATIVE_BACK);
                no.exits[backExit] = EXIT_OPEN;
                no.distance_from_previous_mm = traveled;
                no.goal_detected = false;

                printf(
                    "SPEED-RUN STRAIGHT-THRU NODE at d=%.1f mm (expected=%.1f mm)\n",
                    traveled, step->distance_mm);

                handle_confirmed_node(
                    &g_navigation,
                    &routeExecutor,
                    &devices,
                    &odometry,
                    &no,
                    0.0,
                    NULL,
                    &nodeCtx
                );
                // After straight-thru confirmation during speed-run, force a
                // stop-and-center so odometry drift doesn't cause us to lose
                // the line on the next edge. Re-anchor position on the known
                // node and lock onto the line before continuing.
                robot_devices_set_wheel_speeds(&devices, 0.0, 0.0);
                line_controller_reset(&lineController);
                intersection_tracker_init(&intersectionTracker);
                junctionLockoutActive = false;
                junctionLockoutNormalFrames = 0;
                printf("SPEED-RUN STRAIGHT-THRU: stopped and centered on line\n");
                // NOTE: route_step_index is already incremented by
                // navigation_update -> complete_pending_traversal inside
                // handle_confirmed_node. Do NOT increment again here.
                nodeHandledThisStep = true;
            }
        }

        // 8. Straight-corridor heading snap (sustained straight + low yaw rate)
        if (
            routeExecutor.state == ROUTE_STATE_FOLLOWING_EDGE &&
            !turnActive &&
            !scanningJunction &&
            !probingGap &&
            !lineRecoveryActive &&
            lineCommand.valid &&
            !lineCommand.used_fallback &&
            fabs(lineCommand.lateral_error_mm) <= ODOMETRY_HEADING_SNAP_ERROR_MM &&
            fabs(lineCommand.preview_error_mm) <= ODOMETRY_HEADING_SNAP_PREVIEW_MM &&
            fabs(odometry.pose.angular_velocity_rad_s) <= ODOMETRY_HEADING_SNAP_MAX_YAW_RAD_S
        ) {
            straightCorridorFrames++;
            if (straightCorridorFrames >= ODOMETRY_HEADING_SNAP_STABLE_FRAMES) {
                double snapAlpha = odometry.pose.using_imu_heading
                    ? ODOMETRY_HEADING_SNAP_ALPHA_IMU
                    : ODOMETRY_HEADING_SNAP_ALPHA_ENC;
                odometry_blend_heading_toward_cardinal(&odometry, snapAlpha);
            }
        } else {
            straightCorridorFrames = 0;
        }

        // 9. Handle active junction scan + on-line axle centering
        if (scanningJunction && observationAvailable && !nodeHandledThisStep) {
            MazeDirection heading = DIRECTION_EAST;

            if (
                navigation_heading_from_odom(odometry.pose.heading_rad, &heading) &&
                junction_analyzer_update(
                    &junctionAnalyzer,
                    &intersectionObservation,
                    heading,
                    odometry.pose.distance_mm,
                    dt_seconds,
                    true,
                    &junctionAnalysis
                ) &&
                junctionAnalysis.complete
            ) {
                scanningJunction = false;

                if (junctionAnalysis.aborted) {
                    printf("ERROR: JUNCTION SCAN ABORTED (dist=%.1f mm)\n",
                           junctionAnalysis.scan_distance_mm);
                    holdForInspection = true;
                    route_executor_reset(&routeExecutor);
                    emergency_stop(&devices);
                    continue;
                }

                double distFromStart = hypot(
                    odometry.pose.x_mm - INITIAL_POSE_X_MM,
                    odometry.pose.y_mm - INITIAL_POSE_Y_MM
                );

                bool goalDetected =
                    (junctionAnalysis.goal_pad_detected ||
                     junctionAnalysis.ring_marker_detected) &&
                    distFromStart >= GOAL_MIN_DISTANCE_FROM_START_MM;

                if (goalDetected ||
                    junctionAnalysis.goal_pad_detected ||
                    junctionAnalysis.ring_marker_detected) {
                    markerDepartureActive = true;
                    markerDepartureDistance = odometry.pose.distance_mm;
                }

                // True traveled arc length (accurate on BOTH 90° edges AND curved/diagonal paths!)
                double edgeDist =
                    odometry.pose.distance_mm - previousNodeUnsignedDistance;
                if (edgeDist < 50.0) {
                    edgeDist = hypot(
                        odometry.pose.x_mm - previousNodeX_mm,
                        odometry.pose.y_mm - previousNodeY_mm
                    );
                }

                printf(
                    "JUNCTION COMPLETE: dist=%.1f/%.1f mm | L=%d(%lu/%lu) R=%d(%lu/%lu) "
                    "S=%d(%lu/%lu) | pad=%d ring=%d goal=%d | N=%d E=%d S=%d W=%d\n",
                    junctionAnalysis.scan_distance_mm,
                    junctionAnalysis.target_advance_mm,
                    junctionAnalysis.left_evidence ? 1 : 0,
                    (unsigned long)junctionAnalysis.left_front_hits,
                    (unsigned long)junctionAnalysis.left_middle_hits,
                    junctionAnalysis.right_evidence ? 1 : 0,
                    (unsigned long)junctionAnalysis.right_front_hits,
                    (unsigned long)junctionAnalysis.right_middle_hits,
                    junctionAnalysis.straight_evidence ? 1 : 0,
                    (unsigned long)junctionAnalysis.straight_front_hits,
                    (unsigned long)junctionAnalysis.straight_middle_hits,
                    junctionAnalysis.goal_pad_detected ? 1 : 0,
                    junctionAnalysis.ring_marker_detected ? 1 : 0,
                    goalDetected ? 1 : 0,
                    junctionAnalysis.exits[DIRECTION_NORTH],
                    junctionAnalysis.exits[DIRECTION_EAST],
                    junctionAnalysis.exits[DIRECTION_SOUTH],
                    junctionAnalysis.exits[DIRECTION_WEST]
                );

                // Ignore false branch alarms on smooth S-curves where neither L nor R
                // nor Goal was confirmed, only a continuous straight line!
                if (
                    !junctionAnalysis.left_evidence &&
                    !junctionAnalysis.right_evidence &&
                    junctionAnalysis.straight_evidence &&
                    !junctionAnalysis.goal_pad_detected &&
                    !junctionAnalysis.ring_marker_detected
                ) {
                    intersection_tracker_init(&intersectionTracker);
                    printf("JUNCTION IGNORED (straight-only S-curve glance)\n");
                    continue;
                }

                // Axle is now dead-center ON the junction (projectionAhead = 0.0 mm)
                NavigationObservation no = {0};
                no.node_confirmed = true;
                no.x_mm = odometry.pose.x_mm;
                no.y_mm = odometry.pose.y_mm;
                no.heading = heading;
                for (int d = 0; d < 4; d++) {
                    no.exits[d] = junctionAnalysis.exits[d];
                }
                no.distance_from_previous_mm = edgeDist;
                no.goal_detected = goalDetected;

                handle_confirmed_node(
                    &g_navigation,
                    &routeExecutor,
                    &devices,
                    &odometry,
                    &no,
                    0.0,
                    &junctionAnalysis,
                    &nodeCtx
                );
                nodeHandledThisStep = true;
            }
        }

        // 10. Handle bounded in-place off-side line recovery
        if (lineRecoveryActive) {
            lineRecoveryElapsedSeconds += dt_seconds;

            const LineEstimate *middleEst = &lineEstimates.rows[ROW_MIDDLE];
            bool stableMiddleLine =
                lineCommand.valid &&
                middleEst->valid &&
                !middleEst->ambiguous &&
                middleEst->cluster_count == 1 &&
                fabs(middleEst->position_mm) <= 8.0;

            if (stableMiddleLine)
                lineRecoveryValidFrames++;
            else
                lineRecoveryValidFrames = 0;

            if (lineRecoveryValidFrames >= LINE_RECOVERY_CONFIRM_FRAMES) {
                lineRecoveryActive = false;
                lineRecoveryElapsedSeconds = 0.0;
                junctionLockoutActive = true;
                junctionLockoutStartDistance = odometry.pose.distance_mm;
                junctionLockoutNormalFrames = 0;
                intersection_tracker_init(&intersectionTracker);
                printf("LINE RECOVERY COMPLETE\n");
            } else if (
                lineRecoveryElapsedSeconds * 1000.0 >= LINE_RECOVERY_MAX_DURATION_MS ||
                (odometry.pose.distance_mm - lineRecoveryStartDistance) >=
                    LINE_RECOVERY_MAX_DISTANCE_MM
            ) {
                lineRecoveryActive = false;
                holdForInspection = true;
                printf("LINE RECOVERY FAILED: bounded search exhausted\n");
                route_executor_reset(&routeExecutor);
                emergency_stop(&devices);
                continue;
            }
        }

        // 10B. Aggressive line search: when line is lost during edge following,
        // move forward while sweeping left/right to re-acquire the line.
        // This prevents the robot from crawling blindly off the maze during
        // speed-run returns.
        LineControlCommand searchCmd = {0};
        const LineControlCommand *activeLineCommand = &lineCommand;

        if (
            routeExecutor.state == ROUTE_STATE_FOLLOWING_EDGE &&
            !turnActive &&
            !scanningJunction &&
            !probingGap &&
            !lineRecoveryActive &&
            !junctionLockoutActive &&
            !insideMarkerZone &&
            !lineCommand.valid
        ) {
            if (!lineSearchActive) {
                lineSearchActive = true;
                lineSearchStartDistance = odometry.pose.distance_mm;
                lineSearchElapsedSeconds = 0.0;
                lineSearchDirection = 1.0;
                printf("\nLINE SEARCH ACTIVE: sweeping forward to re-acquire line\n");
            }
        }

        if (lineSearchActive) {
            lineSearchElapsedSeconds += dt_seconds;

            // If line is re-acquired, end search and resume normal tracking.
            if (lineCommand.valid) {
                lineSearchActive = false;
                intersection_tracker_init(&intersectionTracker);
                line_controller_reset(&lineController);
                printf("LINE SEARCH: re-acquired line after %.1f s, resuming tracking\n",
                       lineSearchElapsedSeconds);
            } else if (
                lineSearchElapsedSeconds * 1000.0 >= 4000.0 ||
                (odometry.pose.distance_mm - lineSearchStartDistance) >= 500.0
            ) {
                // Search exhausted: stop and give up.
                lineSearchActive = false;
                holdForInspection = true;
                emergency_stop(&devices);
                printf("LINE SEARCH FAILED: timed out after %.1f s\n",
                       lineSearchElapsedSeconds);
                continue;
            } else {
                // Sweep forward while searching: alternate direction every 500 ms.
                double phase = fmod(lineSearchElapsedSeconds * 1000.0, 1000.0);
                double sweepAngular = (phase < 500.0)
                    ? lineSearchDirection * TURN_ACQUIRE_SWEEP_ANGULAR_RAD_S
                    : -lineSearchDirection * TURN_ACQUIRE_SWEEP_ANGULAR_RAD_S;

                memset(&searchCmd, 0, sizeof(searchCmd));
                searchCmd.valid = true;
                searchCmd.lateral_error_mm = 0.0;
                searchCmd.angular_velocity_rad_s = clamp_double(
                    sweepAngular, -LINE_MAX_ANGULAR_VELOCITY, LINE_MAX_ANGULAR_VELOCITY
                );
                searchCmd.speed_limit_m_s = TURN_ACQUIRE_SEARCH_SPEED_M_S;

                activeLineCommand = &searchCmd;

                if (stepCounter % DEBUG_INTERVAL_STEPS == 0) {
                    printf("LINE SEARCH: t=%.1f s v=%.2f w=%.2f\n",
                           lineSearchElapsedSeconds,
                           TURN_ACQUIRE_SEARCH_SPEED_M_S,
                           sweepAngular);
                }
            }
        }

        if (missionComplete || holdForInspection) {
            emergency_stop(&devices);
            continue;
        }

        // 11. Select active line command for RouteExecutor
        LineControlCommand cappedLineCmd = {0};
        LineControlCommand scanCmd = {0};
        LineControlCommand fallbackCmd = {0};
        LineControlCommand recoveryCommand = {0};

        if (scanningJunction) {
            double scanDist = odometry.pose.distance_mm - junctionAnalyzer.start_distance_mm;
            double remaining_mm = fmax(
                0.0,
                junctionAnalyzer.target_advance_mm - scanDist - JUNCTION_BRAKE_LEAD_MM
            );

            // In Speed-Run, if next action is physically STRAIGHT, blast right through!
            // Otherwise follow smooth braking profile so axle lands cleanly on (X_J, Y_J).
            double straightScanSpeed = thinLineMode
                ? MOTION_THIN_LINE_RETURN_M_S
                : MOTION_SPEED_RUN_CRUISE_M_S;
            double vProfile = speed_run_next_junction_is_straight(
                                  &g_navigation,
                                  odometry.pose.heading_rad)
                ? straightScanSpeed
                : fmax(
                      MOTION_JUNCTION_MIN_APPROACH_M_S,
                      sqrt(2.0 * JUNCTION_CENTER_BRAKE_ACCEL_M_S2 * (remaining_mm / 1000.0))
                  );

            // Follow the black line actively once past the cross-bar ONLY when aligned
            // with our heading (low preview angle), so a 45° diagonal crossing a vertical
            // line does not steer onto the angled side branch during scan!
            bool noSideYet =
                (junctionAnalyzer.left_hits[ROW_FRONT] + junctionAnalyzer.left_hits[ROW_MIDDLE] < 3) &&
                (junctionAnalyzer.right_hits[ROW_FRONT] + junctionAnalyzer.right_hits[ROW_MIDDLE] < 3);
            bool straightLineVisible =
                (scanDist >= 48.0 || (scanDist >= 25.0 && noSideYet)) &&
                !junctionAnalyzer.ring_near_arc_seen &&
                lineCommand.valid &&
                !lineCommand.used_fallback &&
                intersectionObservation.activeCount[ROW_MIDDLE] <= 4 &&
                fabs(lineCommand.lateral_error_mm) <= (noSideYet ? 14.0 : 6.0) &&
                fabs(lineCommand.preview_error_mm) <= (noSideYet ? 14.0 : 6.0);

            if (straightLineVisible) {
                scanCmd = lineCommand;
                scanCmd.speed_limit_m_s = vProfile;
            } else {
                scanCmd = build_heading_hold_command(
                    junctionAnalyzer.locked_heading_rad,
                    odometry.pose.heading_rad,
                    vProfile
                );
            }
            activeLineCommand = &scanCmd;
        } else if (probingGap) {
            scanCmd = build_heading_hold_command(
                gapProbeHeading,
                odometry.pose.heading_rad,
                GAP_PROBE_SPEED_M_S
            );
            activeLineCommand = &scanCmd;
        } else if (lineRecoveryActive) {
            double recoveryPhase = fmod(lineRecoveryElapsedSeconds * 1000.0, 900.0);
            bool middleLineCandidate =
                lineCommand.valid &&
                lineEstimates.rows[ROW_MIDDLE].valid &&
                !lineEstimates.rows[ROW_MIDDLE].ambiguous &&
                lineEstimates.rows[ROW_MIDDLE].cluster_count == 1;

            recoveryCommand.valid = true;
            recoveryCommand.used_fallback = true;
            recoveryCommand.recovery_mode = true;
            recoveryCommand.recovery_reverse = false;
            recoveryCommand.angular_velocity_rad_s = middleLineCandidate
                ? lineCommand.angular_velocity_rad_s
                : (recoveryPhase < 350.0
                       ? lineRecoveryInitialDirection * LINE_RECOVERY_ANGULAR_RAD_S
                       : -lineRecoveryInitialDirection * LINE_RECOVERY_ANGULAR_RAD_S);
            activeLineCommand = &recoveryCommand;
        } else if (routeExecutor.state == ROUTE_STATE_FOLLOWING_EDGE) {
            if (lineCommand.valid) {
                cappedLineCmd = lineCommand;
                if (g_navigation.mode == NAV_MODE_SPEED_RUN) {
                    double traveled =
                        odometry.pose.distance_mm - previousNodeUnsignedDistance;
                    double cap = compute_speed_run_speed_cap(
                        &g_navigation,
                        traveled,
                        odometry.pose.heading_rad
                    );
                    if (thinLineMode && (cap <= 0.0 || cap > MOTION_THIN_LINE_RETURN_M_S)) {
                        cap = MOTION_THIN_LINE_RETURN_M_S;
                    }
                    // Additional safety: if lateral error is significant, force
                    // the speed down aggressively so the robot can re-center on
                    // the line before the next junction. Start reducing at small
                    // errors (0.10x scale), reach junction approach speed at
                    // 0.30x scale, and minimum speed at full error scale.
                    double errorFactor = fabs(lineCommand.lateral_error_mm) /
                        MOTION_ERROR_FULL_SCALE_MM;
                    if (errorFactor > 0.10) {
                        // Progressive slowdown: 0.10x → near cruise, 0.30x → junction approach,
                        // 1.00x → minimum speed. Prevents blowing past junctions while off-line.
                        double slowdownFactor =
                            1.0 - clamp_double(
                                (errorFactor - 0.10) / 0.90,
                                0.0,
                                0.85
                            );
                        double safeCap =
                            MOTION_SPEED_RUN_CRUISE_M_S * slowdownFactor;
                        safeCap = fmax(
                            safeCap,
                            MOTION_SPEED_RUN_JUNCTION_APPROACH_M_S
                        );
                        if (errorFactor > 0.30) {
                            // Beyond 0.30x error, force down to junction approach or below
                            safeCap = MOTION_SPEED_RUN_JUNCTION_APPROACH_M_S *
                                (1.0 - clamp_double(
                                    (errorFactor - 0.30) / 0.70,
                                    0.0,
                                    0.85
                                ));
                            safeCap = fmax(safeCap, MOTION_MIN_SPEED_M_S);
                        }
                        cap = fmin(cap, safeCap);
                    }
                    if (cap > 0.0)
                        cappedLineCmd.speed_limit_m_s = cap;
                } else if (thinLineMode) {
                    cappedLineCmd.speed_limit_m_s = MOTION_THIN_LINE_EXPLORE_M_S;
                }
                activeLineCommand = &cappedLineCmd;
            } else {
                // Deadlock-free momentary line-loss guard
                if (insideMarkerZone || junctionLockoutActive) {
                    fallbackCmd.valid = true;
                    fallbackCmd.speed_limit_m_s = MOTION_MIN_SPEED_M_S;
                    fallbackCmd.lateral_error_mm = lastValidLineCommand.lateral_error_mm;
                    fallbackCmd.angular_velocity_rad_s =
                        lastValidLineCommand.valid &&
                        fabs(lastValidLineCommand.lateral_error_mm) > 5.0
                            ? clamp_double(
                                  LINE_KP * lastValidLineCommand.lateral_error_mm,
                                  -3.0,
                                  3.0
                              )
                            : build_heading_hold_command(
                                  nearest_cardinal_rad(odometry.pose.heading_rad),
                                  odometry.pose.heading_rad,
                                  MOTION_MIN_SPEED_M_S
                              ).angular_velocity_rad_s;
                } else {
                    // Brief debounce frames before gap/dead-end confirmation: hold exact current heading
                    fallbackCmd = build_heading_hold_command(
                        odometry.pose.heading_rad,
                        odometry.pose.heading_rad,
                        MOTION_MIN_SPEED_M_S
                    );
                }
                activeLineCommand = &fallbackCmd;
            }
        }

        // 12. Execute route motion / fast in-place pivot
        RouteExecutionState stateBeforeUpdate = routeExecutor.state;
        RouteExecutionOutput routeOutput = {0};

        bool motorUpdateValid = route_executor_update(
            &routeExecutor,
            &devices,
            &lineEstimates,
            activeLineCommand,
            false,
            dt_seconds,
            &routeOutput
        );

        wheelCommand = routeOutput.wheels;
        motionCommand.line_tracking = routeOutput.line_tracking;
        motionCommand.linear_velocity_m_s = routeOutput.target_linear_velocity_m_s;
        motionCommand.angular_velocity_rad_s = routeOutput.target_angular_velocity_rad_s;

        if (
            stateBeforeUpdate == ROUTE_STATE_TURNING &&
            routeExecutor.state == ROUTE_STATE_FOLLOWING_EDGE
        ) {
            if (g_navigation.pending_traversal) {
                maze_mapper_set_exit_heading(
                    &g_navigation.map,
                    g_navigation.pending_from_node,
                    g_navigation.pending_departure_direction,
                    odometry.pose.heading_rad
                );
            }
            intersection_tracker_init(&intersectionTracker);
            line_controller_reset(&lineController);
            scanningJunction = false;
            probingGap = false;
            junctionLockoutActive = true;
            junctionLockoutStartDistance = odometry.pose.distance_mm;
            junctionLockoutNormalFrames = 0;
            if (markerDepartureActive ||
                g_navigation.pending_from_node == g_navigation.root_node) {
                markerDepartureActive = true;
                markerDepartureDistance = odometry.pose.distance_mm;
            }
            printf("TURN COMPLETE; LINE LOCKED — EDGE FOLLOWING STARTED\n");
        }

        if (routeExecutor.state != lastRouteState) {
            printf("ROUTE STATE: %d -> %d\n", lastRouteState, routeExecutor.state);
            lastRouteState = routeExecutor.state;
        }
        if (routeExecutor.turnController.state != lastTurnState) {
            if (routeExecutor.turnController.state == TURN_STATE_PIVOTING) {
                printf("TURN STARTED (dir=%d target=%.2f rad R=%.1f mm imu=%d)\n",
                       routeExecutor.turnController.direction,
                       routeExecutor.turnController.target_angle_rad,
                       routeExecutor.turnController.turn_radius_mm,
                       routeExecutor.turnController.using_imu ? 1 : 0);
            }
            lastTurnState = routeExecutor.turnController.state;
        }

        // 13. Safety fallback
        if ((!motorUpdateValid || routeOutput.failed) && !routeFailureLogged) {
            routeFailureLogged = true;
            holdForInspection = true;
            emergency_stop(&devices);
            fprintf(stderr, "ROUTE EXECUTION FAILED: motors stopped.\n");
        }

        // 14. Periodic status log
        if (stepCounter % DEBUG_INTERVAL_STEPS == 0) {
            const RobotPose *currentPose = odometry_get_pose(&odometry);
            if (currentPose != NULL) {
                print_robot_status(
                    stepCounter,
                    &lineEstimates,
                    &lineCommand,
                    &motionCommand,
                    &wheelCommand,
                    currentPose,
                    holdForInspection || missionComplete
                );
            }
        }
    }

    emergency_stop(&devices);

    printf("\n============================================\n");
    printf(" CONTROLLER SHUTDOWN\n");
    printf("============================================\n");

    wb_robot_cleanup();

    return 0;
}
