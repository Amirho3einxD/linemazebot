
#ifndef MAZE_CONFIG_H
#define MAZE_CONFIG_H


// ==========================================
// ROBOT GENERAL CONFIGURATION
// ==========================================

// Webots simulation timestep (milliseconds)
#define TIME_STEP_MS 1


// ==========================================
// SENSOR CONFIGURATION
// ==========================================

// 3 rows, 7 sensors per row
#define SENSOR_COUNT 7
#define SENSOR_ROW_COUNT 3

// Sensor row indexes
#define ROW_FRONT  0
#define ROW_MIDDLE 1
#define ROW_REAR   2


// ==========================================
// WHEEL CONFIGURATION
// ==========================================

// Wheel radius (meters)
#define WHEEL_RADIUS_M 0.035

// Distance between left and right wheel centers (meters)
// Based on wheel centers at +62mm and -62mm
#define WHEEL_TRACK_M 0.124

// Maximum wheel angular velocity (rad/s)
#define MAX_WHEEL_ANGULAR_SPEED 35.0


// ==========================================
// MATHEMATICAL CONSTANTS
// ==========================================

#define MAZE_PI 3.14159265358979323846

// ==========================================
// SENSOR CALIBRATION DEFAULTS
// ==========================================

// Initial reference values for the current Webots sensor model
#define SENSOR_WHITE_REFERENCE 970.0
#define SENSOR_BLACK_REFERENCE 350.0

// Minimum valid difference between white and black
#define SENSOR_MIN_CONTRAST 100.0

// ==========================================
// LINE ESTIMATION CONFIGURATION
// ==========================================

// Distance between adjacent sensors (millimeters)
#define SENSOR_SPACING_MM 10.0

// Minimum normalized darkness to detect a line
#define SENSOR_LINE_THRESHOLD 0.30

// ==========================================
// INTERSECTION DETECTOR CONFIGURATION
// ==========================================

// Minimum active sensors for a wide pattern
#define INTERSECTION_WIDE_ACTIVE_MIN 5

// Number of sensors per lateral side
#define INTERSECTION_SIDE_SENSOR_COUNT 3

// ==========================================
// MAZE MAPPING CONFIGURATION
// ==========================================

// Maximum number of junctions/nodes
#define MAX_MAZE_NODES 128

// Maximum number of connections/edges
#define MAX_MAZE_EDGES 256

// ==========================================
// ODOMETRY CONFIGURATION
// ==========================================

// Encoder direction correction
#define LEFT_ENCODER_SIGN  1.0
#define RIGHT_ENCODER_SIGN 1.0

// Initial robot position
#define INITIAL_POSE_X_MM 0.0
#define INITIAL_POSE_Y_MM 0.0
#define INITIAL_HEADING_RAD 0.0

// ==========================================
// LINE CONTROLLER CONFIGURATION
// ==========================================

// Proportional gain
#define LINE_KP 0.022

// Derivative gain
#define LINE_KD 0.00045

// Front sensor preview gain
#define LINE_PREVIEW_GAIN 0.004

// Maximum requested angular velocity (rad/s)
#define LINE_MAX_ANGULAR_VELOCITY 2.0

// Derivative low-pass filter
#define LINE_DERIVATIVE_FILTER_ALPHA 0.65

// ==========================================
// MOTION PLANNER CONFIGURATION
// ==========================================

// Initial cruise speed
#define MOTION_CRUISE_SPEED_M_S 0.24

// Minimum normal tracking speed
#define MOTION_MIN_SPEED_M_S 0.08

// Maximum permitted lateral acceleration
#define MOTION_MAX_LATERAL_ACCEL_M_S2 0.80

// Linear acceleration and deceleration
#define MOTION_MAX_ACCEL_M_S2 0.80
#define MOTION_MAX_DECEL_M_S2 1.50

// Angular acceleration
#define MOTION_MAX_ANGULAR_ACCEL_RAD_S2 8.0

// Line deviation speed management
#define MOTION_ERROR_FULL_SCALE_MM 30.0
#define MOTION_ERROR_SPEED_REDUCTION 0.35

// ==========================================
// PATH PLANNER CONFIGURATION
// ==========================================

// Maximum route steps:
// Four heading states per maze node
#define MAX_PATH_STEPS (MAX_MAZE_NODES * 4)

// Estimated straight travel speed
#define PATH_PLANNER_CRUISE_SPEED_M_S 0.30

// Estimated 90-degree turn time penalty
#define PATH_PLANNER_TURN_90_PENALTY_S 0.25

// Estimated 180-degree turn time penalty
#define PATH_PLANNER_TURN_180_PENALTY_S 0.55

// ==========================================
// NAVIGATION CONFIGURATION
// ==========================================

// Maximum allowed position difference
// for identifying an existing maze node
#define MAZE_NODE_MATCH_TOLERANCE_MM 30.0

// ==========================================
// JUNCTION ANALYZER CONFIGURATION
// ==========================================

// Robot geometry in the root Solid coordinate frame.  The drive axle is
// 60 mm behind the body origin and the front sensor row is 72.5 mm ahead.
#define DRIVE_AXLE_REARWARD_OFFSET_MM 60.0
#define FRONT_SENSOR_ROW_FORWARD_OFFSET_MM 72.5

// Measured from the 3072 px texture mapped onto the 6.4 m floor.
#define MAZE_LINE_WIDTH_MM 25.0

// The first possible-intersection frame sees the leading edge of the branch
// under the front row.  Move the axle-to-front-row distance plus half the
// stroke width to place the drive axle at the junction center.
#define JUNCTION_SCAN_DISTANCE_MM \
    (DRIVE_AXLE_REARWARD_OFFSET_MM + \
     FRONT_SENSOR_ROW_FORWARD_OFFSET_MM + \
     MAZE_LINE_WIDTH_MM / 2.0)

#define JUNCTION_HEADING_KP 4.0
#define JUNCTION_HEADING_KD 0.20
#define JUNCTION_HEADING_MAX_ANGULAR_RAD_S 1.5

#define JUNCTION_STRAIGHT_EVIDENCE_DELAY_MM 35.0

// Minimum detection frames per sensor row
#define JUNCTION_MIN_ROW_HITS 2

// Maximum scan frames before timeout
#define JUNCTION_SCAN_MAX_FRAMES 3000

// ==========================================
// TURN CONTROLLER CONFIGURATION
// ==========================================

// Initial braking before rotation
#define TURN_BRAKE_DURATION_MS 20.0

// Maximum angular acceleration during pivot
#define TURN_MAX_ANGULAR_ACCEL_RAD_S2 120.0

// Pivot wheel speed limits
#define TURN_MAX_PIVOT_WHEEL_SPEED_RAD_S MAX_WHEEL_ANGULAR_SPEED
#define TURN_MIN_PIVOT_WHEEL_SPEED_RAD_S 0.8

// Rotation completion tolerance
#define TURN_ANGLE_TOLERANCE_RAD 0.025

// Encoder direction tolerance
#define TURN_ENCODER_TOLERANCE_RAD 0.0001

// Maximum total turn duration
#define TURN_MAX_DURATION_MS 8000.0


// ==========================================
// LINE REACQUISITION
// ==========================================

// Slow forward movement after pivot
#define TURN_ACQUIRE_SPEED_M_S 0.030

// Maximum search distance
#define TURN_ACQUIRE_MAX_DISTANCE_MM 60.0

// Maximum steering correction during acquisition
#define TURN_ACQUIRE_MAX_ANGULAR_RAD_S 0.65

// When the selected line is not in view, crawl forward while searching a
// bounded heading arc.  This lets the forward sensor rows reach the outgoing
// stroke without sweeping the robot away from the junction center.
#define TURN_ACQUIRE_SEARCH_HALF_ANGLE_RAD 0.16
#define TURN_ACQUIRE_SEARCH_ANGULAR_RAD_S 0.65

// Middle sensor row centering tolerance
#define TURN_ACQUIRE_CENTER_TOLERANCE_MM 10.0
#define TURN_ACQUIRE_ACCEPT_TOLERANCE_MM 6.0
#define TURN_ACQUIRE_MEASUREMENT_EPSILON_MM 1.0
#define TURN_ACQUIRE_ROW_CONSISTENCY_MM 6.0
#define TURN_ACQUIRE_STABLE_FRAMES 8
#define TURN_ACQUIRE_DIAGNOSTIC_INTERVAL_MS 100.0

// Consecutive frames required to reacquire line
#define TURN_ACQUIRE_CONFIRM_FRAMES 5

// Maximum acquisition duration
#define TURN_ACQUIRE_MAX_DURATION_MS 2500.0
#define LINE_RECOVERY_MAX_DURATION_MS 1500.0
#define LINE_RECOVERY_MAX_DISTANCE_MM 80.0
#define LINE_RECOVERY_ANGULAR_RAD_S 0.75
#define LINE_RECOVERY_CONFIRM_FRAMES 100
#define JUNCTION_CLEARANCE_DISTANCE_MM 45.0
#define JUNCTION_REARM_NORMAL_FRAMES 10

#endif
