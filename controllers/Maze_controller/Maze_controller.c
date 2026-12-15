
/*
 * MAZE ROBOT MAIN CONTROLLER
 * Webots R2027a
 *
 * Modular controller architecture
 *
 * Integrated modules:
 * - Robot device management
 * - 21 infrared sensors
 * - Sensor calibration and normalization
 * - Three-row line estimation
 * - Intersection pattern detection
 * - Temporal event tracking
 * - Wheel encoder odometry
 * - PD line controller
 * - Adaptive motion planner
 * - Differential drive motor control
 * - Maze mapping initialization
 * - DFS navigation initialization
 *
 * Initial integration behavior:
 * - Follow the detected line
 * - Update robot odometry
 * - Monitor possible intersections
 * - Stop after confirmed branch or line loss
 *
 * Automatic maze traversal will be connected
 * after intersection geometry and turn execution
 * are implemented.
 */

#include <stdio.h>
#include <math.h>
#include <stdbool.h>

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

#define DEBUG_INTERVAL_STEPS 100

static double normalize_angle_rad(double angle) {
    return atan2(sin(angle), cos(angle));
}

static double clamp_value(double value, double minimum, double maximum) {
    if (value < minimum)
        return minimum;
    if (value > maximum)
        return maximum;
    return value;
}


// ==========================================
// EMERGENCY MOTOR STOP
// ==========================================

static void emergency_stop(
    const RobotDevices *devices
) {

    if (devices == NULL)
        return;

    robot_devices_set_wheel_speeds(
        devices,
        0.0,
        0.0
    );
}


// ==========================================
// PRINT ROBOT STATUS
// ==========================================

static void print_robot_status(
    unsigned long step,
    const SensorFrame *frame,
    const LineEstimateSet *line,
    const LineControlCommand *lineCommand,
    const MotionCommand *motion,
    const MotorWheelCommand *wheels,
    const RobotPose *pose,
    bool branchStop
) {

    if (
        frame == NULL ||
        line == NULL ||
        lineCommand == NULL ||
        motion == NULL ||
        wheels == NULL ||
        pose == NULL
    ) {
        return;
    }


    double middlePosition =
        line->rows[ROW_MIDDLE].valid
        ? line->rows[ROW_MIDDLE].position_mm
        : 0.0;


    double frontPosition =
        line->rows[ROW_FRONT].valid
        ? line->rows[ROW_FRONT].position_mm
        : 0.0;


    double rearPosition =
        line->rows[ROW_REAR].valid
        ? line->rows[ROW_REAR].position_mm
        : 0.0;


    printf(
        "STEP=%lu | "
        "F=%+.1f M=%+.1f R=%+.1f | "
        "ERROR=%+.1f | "
        "V=%.3f W=%+.3f | "
        "L=%+.2f R=%+.2f | "
        "X=%+.1f Y=%+.1f H=%+.2f | "
        "STOP=%d\n",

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

        branchStop ? 1 : 0
    );

    (void)frame;
}

static void print_line_loss_diagnostics(
    unsigned long step,
    const SensorFrame *frame,
    const LineEstimateSet *estimates,
    const LineController *controller
) {
    printf("LINE LOSS: step=%lu controller_initialized=%d\n",
           step, controller != NULL && controller->initialized ? 1 : 0);
    for (int row = 0; row < SENSOR_ROW_COUNT; row++) {
        uint8_t mask = 0;
        printf("LINE LOSS ROW %d raw=", row);
        for (int i = 0; i < SENSOR_COUNT; i++) {
            printf("%.0f ", frame->raw[row][i]);
            if (frame->valid[row][i] &&
                frame->darkness[row][i] >= SENSOR_LINE_THRESHOLD)
                mask |= (uint8_t)(1U << i);
        }
        printf("dark=");
        for (int i = 0; i < SENSOR_COUNT; i++)
            printf("%.2f ", frame->darkness[row][i]);
        printf("valid=");
        for (int i = 0; i < SENSOR_COUNT; i++)
            printf("%d", frame->valid[row][i] ? 1 : 0);
        printf(" mask=%02X estimate_valid=%d position=%.1f clusters=%d\n",
               (unsigned)mask,
               estimates->rows[row].valid ? 1 : 0,
               estimates->rows[row].position_mm,
               estimates->rows[row].cluster_count);
    }
}


// ==========================================
// MAIN
// ==========================================

int main(void) {

    // ======================================
    // WEBOTS INITIALIZATION
    // ======================================

    wb_robot_init();


    printf("\n");
    printf("============================================\n");
    printf("       MODULAR MAZE ROBOT CONTROLLER        \n");
    printf("============================================\n");


    // ======================================
    // CHECK SIMULATION TIMESTEP
    // ======================================

    double basicTimeStep =
        wb_robot_get_basic_time_step();


    if (
        fabs(
            basicTimeStep -
            (double)TIME_STEP_MS
        ) > 0.001
    ) {

        fprintf(
            stderr,
            "ERROR: Controller timestep mismatch.\n"
            "Controller: %d ms\n"
            "World: %.3f ms\n",
            TIME_STEP_MS,
            basicTimeStep
        );

        wb_robot_cleanup();

        return 1;
    }


    const double dt_seconds =
        (double)TIME_STEP_MS / 1000.0;


    printf(
        "Simulation timestep: %.1f ms\n",
        basicTimeStep
    );


    // ======================================
    // INITIALIZE ROBOT DEVICES
    // ======================================

    RobotDevices devices = {0};


    if (!robot_devices_init(&devices)) {

        fprintf(
            stderr,
            "ERROR: Robot device initialization failed.\n"
        );

        wb_robot_cleanup();

        return 1;
    }
    // ==========================================
// INITIAL SENSOR SYNCHRONIZATION
// ==========================================

printf("\nSynchronizing sensors and encoders...\n");
fflush(stdout);

if (wb_robot_step(TIME_STEP_MS) == -1) {

    fprintf(
        stderr,
        "ERROR: Initial Webots synchronization failed.\n"
    );

    wb_robot_cleanup();

    return 1;
}

printf("Initial sensor synchronization: OK\n");
fflush(stdout);

    // ======================================
    // INITIALIZE SENSOR PROCESSING
    // ======================================

    SensorCalibration calibration = {0};

    SensorFrame sensorFrame = {0};

    sensors_calibration_init(&calibration);


    // ======================================
    // INITIALIZE LINE ESTIMATION
    // ======================================

    LineEstimateSet lineEstimates = {0};


    // ======================================
    // INITIALIZE INTERSECTION SYSTEM
    // ======================================

    IntersectionObservation intersectionObservation = {0};

    IntersectionTracker intersectionTracker = {0};

    TrackedIntersectionEvent trackedEvent = {0};

    intersection_tracker_init(
        &intersectionTracker
    );

    JunctionAnalyzer junctionAnalyzer = {0};
    JunctionAnalysis junctionAnalysis = {0};
    junction_analyzer_init(&junctionAnalyzer);


    // ======================================
    // INITIALIZE ODOMETRY
    // ======================================

    Odometry odometry = {0};


    if (
        !odometry_init(
            &odometry,
            &devices,
            INITIAL_POSE_X_MM,
            INITIAL_POSE_Y_MM,
            INITIAL_HEADING_RAD
        )
    ) {

        fprintf(
            stderr,
            "ERROR: Odometry initialization failed.\n"
        );

        emergency_stop(&devices);

        wb_robot_cleanup();

        return 1;
    }


    // ======================================
    // INITIALIZE LINE CONTROLLER
    // ======================================

    LineController lineController = {0};

    line_controller_init(
        &lineController
    );


    // ======================================
    // INITIALIZE MOTION PLANNER
    // ======================================

    RouteExecutor routeExecutor = {0};
    route_executor_init(&routeExecutor);


    // ======================================
    // INITIALIZE MAZE NAVIGATION
    // ======================================

    Navigation navigation = {0};


    if (
        !navigation_init(
            &navigation,
            NAV_MODE_DFS_EXPLORATION,
            INITIAL_POSE_X_MM,
            INITIAL_POSE_Y_MM,
            DIRECTION_EAST
        )
    ) {

        fprintf(
            stderr,
            "ERROR: Navigation initialization failed.\n"
        );

        emergency_stop(&devices);

        wb_robot_cleanup();

        return 1;
    }


    printf(
        "Navigation initialized. Root node: %u\n",
        navigation.root_node
    );


    // ======================================
    // INITIALIZE OUTPUT STRUCTURES
    // ======================================

    LineControlCommand lineCommand = {0};
    LineControlCommand lastValidLineCommand = {0};

    MotionCommand motionCommand = {0};

    MotorWheelCommand wheelCommand = {0};


    // ======================================
    // EVENT SAFETY STATE
    // ======================================

    bool holdForInspection = false;
    bool scanningJunction = false;
    bool junctionCandidateActive = false;
    bool scanRightFrontCluster = false;
    double junctionCandidateStartDistance = 0.0;
    double junctionScanHeading_rad = INITIAL_HEADING_RAD;
    double previousNodeDistance = 0.0;
    RouteExecutionState lastRouteState = routeExecutor.state;
    TurnState lastTurnState = routeExecutor.turnController.state;
    bool straightDepartureActive = false;
    double straightDepartureStartDistance = 0.0;
    bool routeFailureLogged = false;
    bool lineLossLatched = false;
    bool lineRecoveryActive = false;
    double lineRecoveryStartDistance = 0.0;
    double lineRecoveryElapsedSeconds = 0.0;
    int lineRecoveryValidFrames = 0;
    double lineRecoveryInitialDirection = 1.0;
    int lineRecoveryCooldownFrames = 0;
    unsigned long lastScanLogStep = 0;
    bool junctionLockoutActive = false;
    double junctionLockoutStartDistance = 0.0;
    int junctionLockoutNormalFrames = 0;

    /* The robot must travel from its staging pose to the first real
       junction.  This is a physical approach, not a fabricated node event. */
    MazeSolverDecision initialApproach = {0};
    if (maze_solver_build_direction_decision(
            &initialApproach, SOLVER_ACTION_EXPLORE_NEW_EXIT,
            DIRECTION_EAST, DIRECTION_EAST, -1, false, UINT16_MAX)) {
        route_executor_start(&routeExecutor, &initialApproach);
    }

    unsigned long stepCounter = 0;


    printf("\n");
    printf("============================================\n");
    printf(" ALL INITIALIZATION COMPLETED              \n");
    printf(" LINE FOLLOWING MODE ACTIVE                 \n");
    printf("============================================\n");

    printf(
        "Cruise speed: %.3f m/s\n",
        MOTION_CRUISE_SPEED_M_S
    );

    printf(
        "Maximum wheel speed: %.2f rad/s\n",
        MAX_WHEEL_ANGULAR_SPEED
    );


    // ======================================
    // MAIN CONTROL LOOP
    // ======================================

    while (
        wb_robot_step(TIME_STEP_MS) != -1
    ) {

        stepCounter++;


        // ==================================
        // 1. READ ALL SENSOR VALUES
        // ==================================

        bool allSensorsValid =
            sensors_read_frame(
                &devices,
                &calibration,
                &sensorFrame
            );


        // A partial frame can still be useful
        // for estimating the available line data.

        (void)allSensorsValid;


        // ==================================
        // 2. ESTIMATE LINE POSITION
        // ==================================

        bool lineAvailable =
            line_estimator_process(
                &sensorFrame,
                &lineEstimates
            );


        // ==================================
        // 3. DETECT SENSOR PATTERN
        // ==================================

        bool observationAvailable =
            intersection_detector_process(
                &sensorFrame,
                &lineEstimates,
                &intersectionObservation
            );

// ==========================================
// INITIAL SENSOR DIAGNOSTICS
// ==========================================

if (stepCounter <= 5 && observationAvailable) {

    printf(
        "\nDIAGNOSTIC STEP=%lu\n"
        "LINE AVAILABLE=%d | "
        "PATTERN=%d | "
        "BRANCH=%d | "
        "WIDE=%d | "
        "MULTI=%d | "
        "ACTIVE=%d\n",

        stepCounter,
        lineAvailable,
        intersectionObservation.pattern,
        intersectionObservation.possibleIntersection,
        intersectionObservation.widePattern,
        intersectionObservation.multipleClusters,
        intersectionObservation.totalActiveSensors
    );

    for (int row = 0; row < SENSOR_ROW_COUNT; row++) {

        printf(
            "ROW %d | MASK=%02X | ACTIVE=%d | "
            "LINE VALID=%d | CLUSTERS=%d\n",
            row,
            (unsigned)intersectionObservation.activeMask[row],
            intersectionObservation.activeCount[row],
            lineEstimates.rows[row].valid,
            lineEstimates.rows[row].cluster_count
        );

        printf("RAW: ");

        for (int i = 0; i < SENSOR_COUNT; i++) {
            printf("%.0f ", sensorFrame.raw[row][i]);
        }

        printf("\nDARK: ");

        for (int i = 0; i < SENSOR_COUNT; i++) {
            printf("%.2f ", sensorFrame.darkness[row][i]);
        }

        printf("\n");
    }

    fflush(stdout);
}            


        // ==================================
        // 4. TRACK CONFIRMED EVENTS
        // ==================================

        bool turnActive =
            routeExecutor.state == ROUTE_STATE_TURNING ||
            routeExecutor.turnController.state == TURN_STATE_BRAKING ||
            routeExecutor.turnController.state == TURN_STATE_PIVOTING ||
            routeExecutor.turnController.state == TURN_STATE_ACQUIRING_LINE;

        if (junctionLockoutActive && observationAvailable &&
            odometry.pose.distance_mm - junctionLockoutStartDistance >=
                JUNCTION_CLEARANCE_DISTANCE_MM) {
            if (intersectionObservation.pattern == PATTERN_NORMAL_LINE &&
                !intersectionObservation.possibleIntersection &&
                !intersectionObservation.lineLost) {
                junctionLockoutNormalFrames++;
            } else {
                junctionLockoutNormalFrames = 0;
            }
            if (junctionLockoutNormalFrames >= JUNCTION_REARM_NORMAL_FRAMES) {
                junctionLockoutActive = false;
                intersection_tracker_init(&intersectionTracker);
                printf("JUNCTION LOCKOUT CLEARED\n");
                printf("JUNCTION DETECTOR REARMED\n");
            }
        }

        bool recoveryCooldownActive =
            lineRecoveryCooldownFrames > 0;

        if (observationAvailable && !turnActive && !junctionLockoutActive &&
            !lineRecoveryActive && !recoveryCooldownActive) {

            if (intersectionObservation.possibleIntersection) {
                if (!junctionCandidateActive) {
                    junctionCandidateActive = true;
                    junctionCandidateStartDistance =
                        odometry.pose.distance_mm;
                    double cardinalStep = MAZE_PI / 2.0;
                    junctionScanHeading_rad = normalize_angle_rad(
                        round(odometry.pose.heading_rad / cardinalStep) *
                        cardinalStep);
                }
            } else {
                junctionCandidateActive = false;
            }

            bool trackerUpdated =
                intersection_tracker_update(
                    &intersectionTracker,
                    &intersectionObservation,
                    &trackedEvent
                );


            if (
                trackerUpdated &&
                trackedEvent.newlyDetected
            ) {

                if (
                    trackedEvent.type ==
                    EVENT_BRANCH_CANDIDATE
                ) {

                    printf("\nJUNCTION CONFIRMED; scanning exits.\n");
                    junction_analyzer_begin(&junctionAnalyzer,
                                            junctionCandidateActive
                                                ? junctionCandidateStartDistance
                                                : odometry.pose.distance_mm);
                    scanningJunction = true;
                    junctionCandidateActive = false;
                    scanRightFrontCluster = false;
                    printf("JUNCTION CENTERING: target=%.1f mm axle-from-front-sensors=%.1f mm heading=%.3f rad\n",
                           JUNCTION_SCAN_DISTANCE_MM,
                           DRIVE_AXLE_REARWARD_OFFSET_MM +
                               FRONT_SENSOR_ROW_FORWARD_OFFSET_MM,
                           junctionScanHeading_rad);
                }


                else if (
                    trackedEvent.type ==
                    EVENT_LINE_LOST
                ) {

                    printf(
                        scanningJunction
                            ? "\nLINE LOST DURING JUNCTION SCAN: CONTINUING BOUNDED SCAN\n"
                            : "\nLINE LOSS CONFIRMED. Safe stop requested.\n"
                    );

                    if (!scanningJunction)
                        holdForInspection = true;
                }
            }
        }


        // ==================================
        // 5. UPDATE ODOMETRY
        // ==================================

        bool odometryValid =
            odometry_update(
                &odometry,
                &devices,
                dt_seconds
            );


        if (!odometryValid) {

            fprintf(
                stderr,
                "WARNING: Odometry update failed.\n"
            );
        }

        if (scanningJunction && observationAvailable) {
            int scanRightCount = 0;
            for (int sensor = 0; sensor < 3; sensor++) {
                if (intersectionObservation.activeMask[ROW_FRONT] &
                    (uint8_t)(1u << sensor))
                    scanRightCount++;
            }
            if (scanRightCount >= 2)
                scanRightFrontCluster = true;

            if (stepCounter - lastScanLogStep >= 100) {
                printf("JUNCTION SCAN DISTANCE: %.1f mm heading=%.3f rad\n",
                       odometry.pose.distance_mm -
                       junctionAnalyzer.start_distance_mm,
                       odometry.pose.heading_rad);
                printf("JUNCTION SCAN MASKS: F=%02X M=%02X R=%02X\n",
                       intersectionObservation.activeMask[ROW_FRONT],
                       intersectionObservation.activeMask[ROW_MIDDLE],
                       intersectionObservation.activeMask[ROW_REAR]);
                lastScanLogStep = stepCounter;
            }
            MazeDirection heading;
            NavigationOutput navigationOutput = {0};
            if (navigation_heading_from_odom(odometry.pose.heading_rad,
                                             &heading) &&
                junction_analyzer_update(&junctionAnalyzer,
                                         &intersectionObservation, heading,
                                         odometry.pose.distance_mm,
                                         navigation.has_current_node &&
                                         !navigation.root_is_virtual,
                                         &junctionAnalysis) &&
                junctionAnalysis.complete) {
                scanningJunction = false;
                junctionCandidateActive = false;
                if (!junctionAnalysis.aborted) {
                    if (scanRightFrontCluster &&
                        !junctionAnalysis.right_evidence) {
                        junctionAnalysis.right_evidence = true;
                        junctionAnalysis.right_front_hits =
                            JUNCTION_MIN_ROW_HITS;
                        printf("RIGHT EXIT CONFIRMED FROM FRONT SCAN CLUSTER\n");
                    }
                    if (scanRightFrontCluster &&
                        junctionAnalysis.right_evidence &&
                        junctionAnalysis.left_evidence) {
                        /* On this robot the boundary sensor at index 4 is
                           also active while entering the right branch.  A
                           strong front-right cluster therefore disambiguates
                           that apparent left branch. */
                        junctionAnalysis.left_evidence = false;
                        junctionAnalysis.left_front_hits = 0;
                        junctionAnalysis.left_middle_hits = 0;
                        printf("LEFT EXIT REJECTED: RIGHT BRANCH BOUNDARY PATTERN\n");
                    }
                    printf("JUNCTION SCAN COMPLETE: samples=%lu distance=%.1f mm\n",
                           (unsigned long)junctionAnalysis.sample_count,
                           junctionAnalysis.scan_distance_mm);
                    printf("JUNCTION HEADING: absolute=%d odom=%.2f rad\n",
                           heading, odometry.pose.heading_rad);
                    printf("JUNCTION EXITS: LEFT=%d RIGHT=%d STRAIGHT=%d BACK=%d\n",
                           junctionAnalysis.left_evidence ? EXIT_OPEN : EXIT_UNKNOWN,
                           junctionAnalysis.right_evidence ? EXIT_OPEN : EXIT_UNKNOWN,
                           junctionAnalysis.straight_evidence ? EXIT_OPEN : EXIT_UNKNOWN,
                           navigation.root_is_virtual ? EXIT_UNKNOWN : EXIT_OPEN);
                    printf("INCOMING PATH IDENTIFIED: %s\n",
                           navigation.root_is_virtual ? "NO_PREVIOUS_NODE" : "BACK_OPEN");
                    printf("EXIT EVIDENCE: LEFT F=%lu M=%lu; RIGHT F=%lu M=%lu; STRAIGHT F=%lu M=%lu\n",
                           (unsigned long)junctionAnalysis.left_front_hits,
                           (unsigned long)junctionAnalysis.left_middle_hits,
                           (unsigned long)junctionAnalysis.right_front_hits,
                           (unsigned long)junctionAnalysis.right_middle_hits,
                           (unsigned long)junctionAnalysis.straight_front_hits,
                           (unsigned long)junctionAnalysis.straight_middle_hits);
                    printf("EXIT MAP ABSOLUTE: N=%d E=%d S=%d W=%d\n",
                           junctionAnalysis.exits[DIRECTION_NORTH],
                           junctionAnalysis.exits[DIRECTION_EAST],
                           junctionAnalysis.exits[DIRECTION_SOUTH],
                           junctionAnalysis.exits[DIRECTION_WEST]);
                    NavigationObservation no = {0};
                    no.node_confirmed = true;
                    no.x_mm = odometry.pose.x_mm;
                    no.y_mm = odometry.pose.y_mm;
                    no.heading = heading;
                    for (int d = 0; d < 4; d++)
                        no.exits[d] = EXIT_UNKNOWN;

                    /* Rebuild absolute exits from the current physical
                       heading.  The analyzer evidence is relative to the
                       robot; keeping that conversion here prevents a stale
                       absolute direction from being presented to Navigation. */
                    MazeDirection leftExit =
                        maze_mapper_relative_to_absolute(
                            heading, RELATIVE_LEFT);
                    MazeDirection rightExit =
                        maze_mapper_relative_to_absolute(
                            heading, RELATIVE_RIGHT);
                    MazeDirection straightExit =
                        maze_mapper_relative_to_absolute(
                            heading, RELATIVE_STRAIGHT);
                    MazeDirection backExit =
                        maze_mapper_relative_to_absolute(
                            heading, RELATIVE_BACK);

                    if (junctionAnalysis.left_evidence)
                        no.exits[leftExit] = EXIT_OPEN;
                    if (junctionAnalysis.right_evidence)
                        no.exits[rightExit] = EXIT_OPEN;
                    if (junctionAnalysis.straight_evidence)
                        no.exits[straightExit] = EXIT_OPEN;
                    if (navigation.has_current_node &&
                        !navigation.root_is_virtual)
                        no.exits[backExit] = EXIT_OPEN;
                    no.distance_from_previous_mm =
                        odometry.pose.distance_mm - previousNodeDistance;
                    RouteExecutionOutput arrivalOutput = {0};
                    bool arrivalAccepted = route_executor_update(
                        &routeExecutor, &devices, &lineEstimates,
                        &lineCommand, true, dt_seconds, &arrivalOutput);
                    if (!arrivalAccepted || arrivalOutput.failed) {
                        printf("ERROR: INITIAL/EDGE ARRIVAL HANDOFF FAILED; state=%d\n",
                               routeExecutor.state);
                        holdForInspection = true;
                    } else if (navigation_update(&navigation, &no,
                                          &navigationOutput) &&
                        navigationOutput.valid &&
                        navigationOutput.decision.valid) {
                        /* A solver decision must agree with the physical exit
                           evidence from this scan.  This also protects against
                           a stale absolute-direction entry in the map. */
                        MazeDirection selectedDirection =
                            navigationOutput.decision.absolute_direction;
                        if (selectedDirection > DIRECTION_WEST ||
                            no.exits[selectedDirection] != EXIT_OPEN) {
                            printf("DFS DECISION REJECTED: selected=%d state=%d; "
                                   "scanned exit is not open\n",
                                   selectedDirection,
                                   selectedDirection <= DIRECTION_WEST
                                       ? no.exits[selectedDirection] : -1);

                            const MazeRelativeDirection priority[] = {
                                RELATIVE_STRAIGHT,
                                RELATIVE_LEFT,
                                RELATIVE_RIGHT,
                                RELATIVE_BACK
                            };
                            bool replacementFound = false;
                            for (size_t pi = 0;
                                 pi < sizeof(priority) / sizeof(priority[0]);
                                 ++pi) {
                                MazeDirection candidate =
                                    maze_mapper_relative_to_absolute(
                                        heading, priority[pi]);
                                if (no.exits[candidate] == EXIT_OPEN) {
                                    MazeSolverDecision replacement = {0};
                                    if (maze_solver_build_direction_decision(
                                            &replacement,
                                            SOLVER_ACTION_EXPLORE_NEW_EXIT,
                                            heading, candidate, -1, false,
                                            UINT16_MAX)) {
                                        navigationOutput.decision = replacement;
                                        replacementFound = true;
                                        printf("CONFIRMED EXIT FALLBACK: "
                                               "absolute=%d relative=%d\n",
                                               candidate, priority[pi]);
                                    }
                                    break;
                                }
                            }
                            if (!replacementFound) {
                                printf("ERROR: NO CONFIRMED EXIT FOR DFS DECISION\n");
                                holdForInspection = true;
                            }
                        }
                        if (holdForInspection)
                            navigationOutput.decision.valid = false;
                        printf("NODE REGISTERED: node=%u\n",
                               navigationOutput.current_node);
                        printf("DFS ACTION: action=%d absolute=%d relative=%d\n",
                               navigationOutput.decision.action,
                               navigationOutput.decision.absolute_direction,
                               navigationOutput.decision.relative_direction);
                        previousNodeDistance = odometry.pose.distance_mm;
                        if (route_executor_start(&routeExecutor,
                                                 &navigationOutput.decision)) {
                            printf("ROUTE EXECUTION STARTED: state=%d\n",
                                   routeExecutor.state);
                            if (navigationOutput.decision.relative_direction ==
                                RELATIVE_STRAIGHT) {
                                straightDepartureActive = true;
                                straightDepartureStartDistance =
                                    odometry.pose.distance_mm;
                                printf("JUNCTION DEPARTURE START: STRAIGHT\n");
                            }
                        } else {
                            printf("ERROR: ROUTE EXECUTOR START FAILED\n");
                            holdForInspection = true;
                        }
                    } else {
                        holdForInspection = true;
                    }
                } else {
                    printf("JUNCTION SCAN ABORTED: analyzer timeout or incomplete evidence\n");
                    holdForInspection = true;
                }
            }
        }


        // ==================================
        // 6. CALCULATE LINE CONTROL
        // ==================================

        lineCommand.valid = false;

        if (lineRecoveryActive)
            lineRecoveryElapsedSeconds += dt_seconds;


        if (
            lineAvailable &&
            !holdForInspection
        ) {

            line_controller_update(
                &lineController,
                &lineEstimates,
                dt_seconds,
                &lineCommand
            );
            if (lineCommand.valid)
                lastValidLineCommand = lineCommand;
        }

        if (!scanningJunction && !junctionCandidateActive &&
            routeExecutor.state == ROUTE_STATE_FOLLOWING_EDGE &&
            !lineCommand.valid) {
            if (!lineRecoveryActive && !lineLossLatched) {
                lineLossLatched = true;
                printf("LINE TRACKING LOST: no valid front/middle estimate; stopping\n");
                print_line_loss_diagnostics(stepCounter, &sensorFrame,
                                            &lineEstimates, &lineController);
                lineRecoveryActive = true;
                lineRecoveryStartDistance = odometry.pose.distance_mm;
                lineRecoveryElapsedSeconds = 0.0;
                lineRecoveryValidFrames = 0;
                lineRecoveryInitialDirection =
                    lastValidLineCommand.angular_velocity_rad_s < 0.0
                        ? -1.0
                        : 1.0;
                // A line-loss/recovery sequence is not a junction.  Clear
                // any branch candidate accumulated immediately before loss
                // so it cannot be confirmed when recovery finishes.
                intersection_tracker_init(&intersectionTracker);
                printf("LINE LOSS RECOVERY STARTED\n");
            }
        }

        if (lineRecoveryActive) {
            const LineEstimate *middleEstimate =
                &lineEstimates.rows[ROW_MIDDLE];
            bool stableMiddleLine =
                lineCommand.valid && middleEstimate->valid &&
                !middleEstimate->ambiguous &&
                middleEstimate->cluster_count == 1 &&
                fabs(middleEstimate->position_mm) <= 5.0;

            // Count consecutive, usable middle-row observations. Any gap or
            // ambiguous/out-of-range reading restarts the confirmation time.
            if (stableMiddleLine)
                lineRecoveryValidFrames++;
            else
                lineRecoveryValidFrames = 0;

            if (lineRecoveryValidFrames >= LINE_RECOVERY_CONFIRM_FRAMES) {
                lineRecoveryActive = false;
                lineRecoveryElapsedSeconds = 0.0;
                lineRecoveryCooldownFrames = 10;
                junctionLockoutActive = true;
                junctionLockoutStartDistance = odometry.pose.distance_mm;
                junctionLockoutNormalFrames = 0;
                intersection_tracker_init(&intersectionTracker);
                printf("LINE RECOVERY COMPLETE\n");
            }
        }

        if (lineCommand.valid)
            lineLossLatched = false;

        if (lineRecoveryCooldownFrames > 0 &&
            lineCommand.valid) {
            lineRecoveryCooldownFrames--;
        }


        // ==================================
        // 7. EXECUTE THE CURRENT NAVIGATION DECISION
        // ==================================

        const LineControlCommand *activeLineCommand = &lineCommand;
        LineControlCommand recoveryCommand = {0};
        if (lineRecoveryActive) {
            double recoveryPhase = fmod(lineRecoveryElapsedSeconds * 1000.0, 600.0);
            bool middleLineCandidate =
                lineCommand.valid &&
                lineEstimates.rows[ROW_MIDDLE].valid &&
                !lineEstimates.rows[ROW_MIDDLE].ambiguous &&
                lineEstimates.rows[ROW_MIDDLE].cluster_count == 1;
            const LineEstimate *rearEstimate =
                &lineEstimates.rows[ROW_REAR];
            bool rearLineCandidate =
                rearEstimate->valid && !rearEstimate->ambiguous &&
                rearEstimate->cluster_count == 1 &&
                isfinite(rearEstimate->position_mm);
            recoveryCommand.valid = true;
            recoveryCommand.used_fallback = true;
            recoveryCommand.recovery_mode = true;
            recoveryCommand.recovery_reverse = !middleLineCandidate;
            recoveryCommand.angular_velocity_rad_s = middleLineCandidate
                ? lineCommand.angular_velocity_rad_s
                : (rearLineCandidate
                       ? -LINE_KP * rearEstimate->position_mm
                       : (recoveryPhase < 120.0
                              ? lineRecoveryInitialDirection *
                                LINE_RECOVERY_ANGULAR_RAD_S
                              : -lineRecoveryInitialDirection *
                                LINE_RECOVERY_ANGULAR_RAD_S));
            activeLineCommand = &recoveryCommand;
        }
        if (scanningJunction || junctionCandidateActive) {
            /* Keep the incoming cardinal heading while the front sensor row
               crosses the junction.  Plan speed from remaining distance so
               the drive axle, rather than the forward sensor row, reaches
               the junction center before the pivot. */
            double scanStartDistance = scanningJunction
                ? junctionAnalyzer.start_distance_mm
                : junctionCandidateStartDistance;
            double scanDistance = fmax(
                0.0,
                odometry.pose.distance_mm - scanStartDistance);
            double remainingDistance_mm =
                JUNCTION_SCAN_DISTANCE_MM - scanDistance;
            if (remainingDistance_mm < 0.0)
                remainingDistance_mm = 0.0;
            double scanSpeed = sqrt(
                2.0 * MOTION_MAX_DECEL_M_S2 *
                remainingDistance_mm / 1000.0);
            if (scanSpeed > MOTION_CRUISE_SPEED_M_S)
                scanSpeed = MOTION_CRUISE_SPEED_M_S;

            double headingError = normalize_angle_rad(
                junctionScanHeading_rad - odometry.pose.heading_rad);
            double headingCorrection =
                JUNCTION_HEADING_KP * headingError -
                JUNCTION_HEADING_KD *
                    odometry.pose.angular_velocity_rad_s;

            recoveryCommand.valid = true;
            recoveryCommand.used_fallback = true;
            recoveryCommand.recovery_mode = false;
            recoveryCommand.speed_override = true;
            recoveryCommand.target_linear_velocity_m_s = scanSpeed;
            recoveryCommand.lateral_error_mm = 0.0;
            recoveryCommand.preview_error_mm = 0.0;
            recoveryCommand.angular_velocity_rad_s = clamp_value(
                headingCorrection,
                -JUNCTION_HEADING_MAX_ANGULAR_RAD_S,
                JUNCTION_HEADING_MAX_ANGULAR_RAD_S);
            activeLineCommand = &recoveryCommand;
        }
        else if (straightDepartureActive) {
            if (lineCommand.valid) {
                straightDepartureActive = false;
                printf("OUTGOING LINE ACQUIRED\n");
                printf("EDGE FOLLOWING STARTED\n");
            } else if (lastValidLineCommand.valid &&
                       odometry.pose.distance_mm -
                       straightDepartureStartDistance <=
                       TURN_ACQUIRE_MAX_DISTANCE_MM) {
                activeLineCommand = &lastValidLineCommand;
            } else {
                printf("JUNCTION DEPARTURE FAILED: LINE ACQUISITION TIMEOUT\n");
                straightDepartureActive = false;
                holdForInspection = true;
                printf("ROUTE EXECUTOR RESET: reason=STRAIGHT_DEPARTURE_TIMEOUT\n");
                route_executor_reset(&routeExecutor);
            }
        }

        if (lineRecoveryActive &&
            (lineRecoveryElapsedSeconds * 1000.0 >= LINE_RECOVERY_MAX_DURATION_MS ||
             odometry.pose.distance_mm - lineRecoveryStartDistance >=
                 LINE_RECOVERY_MAX_DISTANCE_MM)) {
            lineRecoveryActive = false;
            holdForInspection = true;
            printf("LINE RECOVERY FAILED: bounded search exhausted\n");
            printf("ROUTE EXECUTOR RESET: reason=LINE_RECOVERY_FAILED\n");
            route_executor_reset(&routeExecutor);
        }

        RouteExecutionState stateBeforeUpdate = routeExecutor.state;
        RouteExecutionOutput routeOutput = {0};
        bool motorUpdateValid = route_executor_update(
            &routeExecutor, &devices, &lineEstimates, activeLineCommand,
            false, dt_seconds, &routeOutput);
        wheelCommand = routeOutput.wheels;
        motionCommand.line_tracking = routeOutput.line_tracking;
        motionCommand.linear_velocity_m_s =
            routeOutput.target_linear_velocity_m_s;
        motionCommand.angular_velocity_rad_s =
            routeOutput.target_angular_velocity_rad_s;

        if (stateBeforeUpdate == ROUTE_STATE_TURNING &&
            routeExecutor.state == ROUTE_STATE_FOLLOWING_EDGE) {
            intersection_tracker_init(&intersectionTracker);
            scanningJunction = false;
            junctionLockoutActive = true;
            junctionLockoutStartDistance = odometry.pose.distance_mm;
            junctionLockoutNormalFrames = 0;
            line_controller_reset(&lineController);
            printf("JUNCTION LOCKOUT ACTIVE: start=%.1f mm clearance=%.1f mm\n",
                   junctionLockoutStartDistance,
                   JUNCTION_CLEARANCE_DISTANCE_MM);
            printf("OUTGOING LINE ACQUIRED\n");
            printf("EDGE FOLLOWING STARTED\n");
        }

        if (routeExecutor.state != lastRouteState) {
            printf("ROUTE STATE: %d -> %d\n",
                   lastRouteState, routeExecutor.state);
            if (routeExecutor.state == ROUTE_STATE_ARRIVED)
                printf("NEXT NODE CONFIRMED\n");
            lastRouteState = routeExecutor.state;
        }
        if (routeExecutor.turnController.state != lastTurnState) {
            printf("TURN STATE: %d -> %d\n",
                   lastTurnState, routeExecutor.turnController.state);
            if (routeExecutor.turnController.state == TURN_STATE_PIVOTING)
                printf("TURN STARTED\n");
            if (routeExecutor.turnController.state == TURN_STATE_COMPLETE)
                printf("TURN COMPLETE; LINE REACQUIRED\n");
            lastTurnState = routeExecutor.turnController.state;
        }


        // ==================================
        // 9. SAFETY FALLBACK
        // ==================================

        if ((!motorUpdateValid || routeOutput.failed) &&
            !routeFailureLogged) {
            routeFailureLogged = true;

            emergency_stop(&devices);

            fprintf(
                stderr,
                "ROUTE EXECUTION FAILED: motors stopped.\n"
            );
        }


        // ==================================
        // 10. PERIODIC DEBUG INFORMATION
        // ==================================

        if (
            stepCounter %
            DEBUG_INTERVAL_STEPS == 0
        ) {

            const RobotPose *currentPose =
                odometry_get_pose(&odometry);


            if (currentPose != NULL) {

                print_robot_status(
                    stepCounter,
                    &sensorFrame,
                    &lineEstimates,
                    &lineCommand,
                    &motionCommand,
                    &wheelCommand,
                    currentPose,
                    holdForInspection
                );
            }
        }
    }


    // ======================================
    // STOP MOTORS BEFORE EXIT
    // ======================================

    emergency_stop(&devices);


    printf("\n");
    printf("============================================\n");
    printf(" CONTROLLER SHUTDOWN                       \n");
    printf("============================================\n");


    wb_robot_cleanup();


    return 0;
}

// ==========================================
// MODULE IMPLEMENTATION INCLUDES
// Unity Build - No Makefile Modification
// ==========================================

#include "robot_devices.c"

#define clamp_value sensors_clamp_value
#include "sensors.c"
#undef clamp_value

#include "line_estimator.c"
#include "intersection_detector.c"
#include "intersection_tracker.c"
#include "junction_analyzer.c"
#include "maze_mapper.c"
#include "odometry.c"

#define clamp_value line_controller_clamp_value
#include "line_controller.c"
#undef clamp_value

#define clamp_value motion_planner_clamp_value
#include "motion_planner.c"
#undef clamp_value

#include "motor_control.c"
#include "maze_solver.c"
#include "maze_solver_dfs.c"
#include "maze_solver_tremaux.c"

#define get_relative_direction path_planner_get_relative_direction
#include "path_planner.c"
#undef get_relative_direction

#include "navigation.c"

#define clamp_value turn_controller_clamp_value
#include "turn_controller.c"
#undef clamp_value

#include "route_executor.c"

#define get_relative_direction route_memory_get_relative_direction
#include "route_memory.c"
#undef get_relative_direction
