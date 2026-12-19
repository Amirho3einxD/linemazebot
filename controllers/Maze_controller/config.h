#ifndef MAZE_CONFIG_H
#define MAZE_CONFIG_H


// ==========================================
// ROBOT GENERAL CONFIGURATION
// ==========================================

// Webots simulation timestep (milliseconds)
#define TIME_STEP_MS 1


// ==========================================
// SENSOR CONFIGURATION (3 x 7 CNY70)
// ==========================================

// 3 rows, 7 sensors per row
#define SENSOR_COUNT 7
#define SENSOR_ROW_COUNT 3

// Sensor row indexes
#define ROW_FRONT  0
#define ROW_MIDDLE 1
#define ROW_REAR   2

// Physical distances from drive wheel axle (X = -60.0 mm) to sensor rows
#define SENSOR_FRONT_OFFSET_FROM_AXLE_MM  132.5
#define SENSOR_MIDDLE_OFFSET_FROM_AXLE_MM 122.5
#define SENSOR_REAR_OFFSET_FROM_AXLE_MM   112.5

// Nominal maze black line width (millimeters)
#define MAZE_LINE_WIDTH_MM 25.0

// Clearance around start/goal markers (green/red rings & solid goal pads)
#define START_ZONE_CLEARANCE_MM  135.0
#define MARKER_ZONE_CLEARANCE_MM 135.0


// ==========================================
// WHEEL CONFIGURATION (4 cm DIAMETER WHEELS)
// ==========================================

// Wheel radius: 4.0 cm diameter => 2.0 cm = 0.020 m radius
#define WHEEL_RADIUS_M 0.020

// Distance between left and right wheel centers (meters)
// Based on wheel centers at +62mm and -62mm
#define WHEEL_TRACK_M 0.124

// Maximum wheel angular velocity (rad/s) -> 140 * 0.020 = 2.8 m/s max
#define MAX_WHEEL_ANGULAR_SPEED 140.0


// ==========================================
// IMU CONFIGURATION (ICM-42688 / IM-621)
// ==========================================

#define IMU_GYRO_DEVICE_NAME  "imu gyro"
#define IMU_ACCEL_DEVICE_NAME "imu accelerometer"

// Sign multiplier for Z-axis yaw rate (+1.0 = CCW positive)
#define IMU_GYRO_Z_SIGN 1.0

// Stationary startup frames for gyro Z bias estimation
#define IMU_CALIBRATION_SAMPLES 25

// Heading snap parameters while tracking a clean straight cardinal corridor
// Tight 0.12 rad (~6.8 deg) gate preserves 15/30/45/60 deg non-90° corridors!
#define ODOMETRY_HEADING_SNAP_ERROR_MM      5.5
#define ODOMETRY_HEADING_SNAP_PREVIEW_MM    5.5
#define ODOMETRY_HEADING_SNAP_MAX_RAD       0.12
#define ODOMETRY_HEADING_SNAP_MAX_YAW_RAD_S 0.12
#define ODOMETRY_HEADING_SNAP_STABLE_FRAMES 100
#define ODOMETRY_HEADING_SNAP_ALPHA_IMU     0.008
#define ODOMETRY_HEADING_SNAP_ALPHA_ENC     0.05


// ==========================================
// MATHEMATICAL CONSTANTS
// ==========================================

#define MAZE_PI 3.14159265358979323846


// ==========================================
// SENSOR CALIBRATION DEFAULTS (CNY70 — ADAPTIVE)
// 7-ray CNY70 optical spot (aperture 1.12, +/-5.02 mm spot): white ~900,
// black ~90-150, faded gray ~740-780, red ring ~855-865. Auto-adapts to light!
// ==========================================

#define SENSOR_WHITE_REFERENCE 900.0
#define SENSOR_BLACK_REFERENCE 120.0
#define SENSOR_MIN_CONTRAST    100.0
#define SENSOR_ADAPTIVE_MIN_WHITE 350.0
#define SENSOR_ADAPTIVE_ALPHA_UP   0.20
#define SENSOR_ADAPTIVE_ALPHA_DOWN 0.08

// Symmetric mid-reflectance red goal ring halo detection (CNY70 IR)
#define RING_HALO_DROP_MIN_RAW      22.0
#define RING_HALO_DROP_MAX_RAW      72.0
#define RING_HALO_TO_DEADEND_MAX_MM 140.0


// ==========================================
// LINE ESTIMATION CONFIGURATION
// ==========================================

#define SENSOR_SPACING_MM     10.0
// 0.064 detects 5mm faded gray lines even centered between sensors in shadows,
// while staying cleanly above white noise and Sibil red ring halo (0.050)
#define SENSOR_LINE_THRESHOLD  0.064


// ==========================================
// INTERSECTION DETECTOR & TRACKER CONFIG
// ==========================================

#define INTERSECTION_WIDE_ACTIVE_MIN   5
#define INTERSECTION_SIDE_SENSOR_COUNT 3

// Adaptive debounce: 3 frames on standard/curved lines, 1 frame on thin 5-10mm lines
#define BRANCH_CONFIRM_FRAMES      3
#define BRANCH_CONFIRM_THIN_FRAMES 1
#define LINE_LOST_CONFIRM_FRAMES   4
#define EVENT_RESET_FRAMES         6


// ==========================================
// MAZE MAPPING CONFIGURATION
// ==========================================

#define MAX_MAZE_NODES 128
#define MAX_MAZE_EDGES 256


// ==========================================
// ODOMETRY CONFIGURATION
// ==========================================

#define LEFT_ENCODER_SIGN   1.0
#define RIGHT_ENCODER_SIGN  1.0

#define INITIAL_POSE_X_MM   0.0
#define INITIAL_POSE_Y_MM   0.0
#define INITIAL_HEADING_RAD 0.0


// ==========================================
// HIGH-SPEED 3-ROW LINE CONTROLLER CONFIG
// ==========================================

// Crisp proportional + geometric heading preview + filtered D for high speed & curves
// KP is base value; speed-dependent scaling applied in line_controller_update
// so high-speed returns track tightly without losing the line.
#define LINE_KP                      0.35
#define LINE_KP_HIGH_SPEED           0.55
#define LINE_KP_SPEED_THRESHOLD_M_S  1.50
#define LINE_KD                      0.0065
#define LINE_PREVIEW_GAIN            0.18
#define LINE_MAX_ANGULAR_VELOCITY    16.0
#define LINE_DERIVATIVE_FILTER_TAU_S 0.006


// ==========================================
// HIGH-SPEED MOTION PLANNER CONFIGURATION
// ==========================================

// Maximum stable exploration speed (stops cleanly on line within 142 mm axle offset)
// Pushed to physical limit for best speed: 4 cm wheels @ 140 rad/s = 2.8 m/s max
#define MOTION_CRUISE_SPEED_M_S 1.80

// Adaptive cruise speed on razor-thin 5-10 mm lines so 5mm bars get ample sensor frames
#define MOTION_THIN_LINE_EXPLORE_M_S 1.10
#define MOTION_THIN_LINE_RETURN_M_S  1.60

// Maximum Speed-Run / Direct-Return straightaway speed on 4 cm wheels
// Match exploration speed for reliable line tracking during returns.
// 4 cm wheels @ 140 rad/s = 2.8 m/s max physical limit; 1.60 m/s stable.
#define MOTION_SPEED_RUN_CRUISE_M_S 1.60

// Speed used during final approach inside a junction before pivot
#define MOTION_JUNCTION_MIN_APPROACH_M_S 0.14

// Target speed when reaching a junction during speed-run / direct-return.
// Conservative 0.60 m/s so the robot can reliably detect, stop on, and pivot
// at any junction without overshooting or losing the line.
#define MOTION_SPEED_RUN_JUNCTION_APPROACH_M_S 0.60

// Speed on straight-away sections during speed-run / direct-return.
// Fast enough for good performance, slow enough to reliably detect junctions.
#define MOTION_SPEED_RUN_STRAIGHT_M_S 1.20

// Extra safety margin added to braking distance to account for odometry drift
// and motor response lag during high-speed returns.
#define SPEED_RUN_BRAKE_SAFETY_MM 25.0

// Minimum normal tracking speed (m/s)
#define MOTION_MIN_SPEED_M_S 0.14

// Lateral acceleration limit — raised for faster cornering at 2.60 m/s
#define MOTION_MAX_LATERAL_ACCEL_M_S2 4.00

// Crisp high-grip linear acceleration (safely below 9.9 m/s^2 caster wheelie limit!)
// and strong anti-lock braking (m/s^2) — pushed for best performance
#define MOTION_MAX_ACCEL_M_S2 7.50
#define MOTION_MAX_DECEL_M_S2 11.00

// Fast angular acceleration for responsive line locking (rad/s^2)
#define MOTION_MAX_ANGULAR_ACCEL_RAD_S2 85.0

// Slow down strongly if line drifts off center (protects tight curves at 2.60 m/s)
#define MOTION_ERROR_FULL_SCALE_MM   26.0
#define MOTION_ERROR_SPEED_REDUCTION  0.78


// ==========================================
// PATH PLANNER CONFIGURATION
// ==========================================

#define MAX_PATH_STEPS (MAX_MAZE_NODES * 4)
#define PATH_PLANNER_CRUISE_SPEED_M_S   MOTION_SPEED_RUN_CRUISE_M_S
#define PATH_PLANNER_TURN_90_PENALTY_S  0.30
#define PATH_PLANNER_TURN_180_PENALTY_S 0.50


// ==========================================
// NAVIGATION CONFIGURATION
// ==========================================

#define MAZE_NODE_MATCH_TOLERANCE_MM    140.0
#define GOAL_MIN_DISTANCE_FROM_START_MM 200.0


// ==========================================
// JUNCTION ANALYZER (STRICT ON-LINE AXLE CENTERING)
// ==========================================

// Lateral branch sampling window after branch confirmation (mm)
// 64 mm covers both 90° cross-bars and 45°/55°/60° diverging Y-junction arms!
#define JUNCTION_BRANCH_WINDOW_MM 64.0

// Straight continuation check window (clearly past cross-bar or diverging Y-arms)
#define JUNCTION_STRAIGHT_CHECK_START_MM 66.0
#define JUNCTION_STRAIGHT_CHECK_END_MM   116.0

// Exact axle-centering bounds so wheels stop ON TOP OF the intersection center
// and pivot strictly ON THE LINE (zero diagonal corner-cutting!)
#define JUNCTION_MIN_CENTER_ADVANCE_MM     125.0
#define JUNCTION_MAX_CENTER_ADVANCE_MM     155.0
#define JUNCTION_DEFAULT_CENTER_ADVANCE_MM 142.0

// Deceleration profile rate while rolling axle onto intersection center (m/s^2)
#define JUNCTION_CENTER_BRAKE_ACCEL_M_S2 8.00

// Lead margin before target_advance_mm so motor lag settles to min speed BEFORE center
#define JUNCTION_BRAKE_LEAD_MM 10.0

// Heading-hold proportional gain while crossing a 25 mm bar without straight line
#define JUNCTION_HEADING_HOLD_KP 6.0

// Minimum detection frames per sensor row (3 normal, 2 on razor-thin 5-10mm lines)
#define JUNCTION_MIN_ROW_HITS      3
#define JUNCTION_MIN_ROW_HITS_THIN 2

// Solid goal pad threshold: continuous wide detection distance (mm)
#define JUNCTION_SOLID_GOAL_DISTANCE_MM     68.0
#define JUNCTION_SOLID_PAD_CENTER_ADVANCE_MM 175.0

// Ring goal/start marker centering & white tip gap (mm)
#define JUNCTION_GOAL_RING_GAP_MIN_MM  10.0
#define JUNCTION_RING_CENTER_EXTRA_MM  52.0
#define JUNCTION_MAX_RING_ADVANCE_MM  200.0

// Maximum scan duration before timeout (milliseconds)
#define JUNCTION_SCAN_MAX_DURATION_MS 2500.0


// ==========================================
// DEAD-END & LINE-GAP BRIDGING CONFIGURATION
// ==========================================

#define DEAD_END_MAX_LATERAL_ERROR_MM 18.0
// Rear row (112.5 mm) clears tip (12.5 mm past grid center) + ~4 mm debounce => 96 mm
#define DEAD_END_TIP_PROJECTION_MM    96.0

// Straight gap-bridge probe: crosses 20-65 mm intentional line breaks seamlessly;
// if still white after 78 mm, confirms real dead end with axle STILL on the line!
#define GAP_MAX_BRIDGE_MM          78.0
#define GAP_PROBE_SPEED_M_S         0.45
#define GAP_REACQUIRE_FRAMES        2


// ==========================================
// HIGH-SPEED CLOSED-LOOP IN-PLACE PIVOT CONFIG
// ==========================================

// Anti-lock controlled braking deceleration before in-place pivot (m/s^2)
#define TURN_BRAKE_DECEL_M_S2          10.50
#define TURN_BRAKE_DURATION_MS         6.0
#define TURN_BRAKE_MAX_DURATION_MS    200.0
#define TURN_REST_ANGULAR_SPEED_RAD_S   0.30

// Trapezoidal angular acceleration/deceleration for ultra-fast zero-skid pivots on 4 cm wheels
// 90 deg in ~140 ms, 180 deg in ~190 ms with zero wheelspin or lateral axle shift
#define TURN_MAX_ANGULAR_ACCEL_RAD_S2    200.0
#define TURN_MAX_ANGULAR_DECEL_RAD_S2    180.0
#define TURN_MAX_PIVOT_WHEEL_SPEED_RAD_S 110.0
#define TURN_MIN_PIVOT_WHEEL_SPEED_RAD_S   2.8

// Arc fallback limits (kept for API compatibility)
#define TURN_ARC_MAX_ANGULAR_RAD_S 3.5
#define TURN_ARC_MIN_ANGULAR_RAD_S 0.9

// Rotation completion tolerance (rad, ~1.2 deg)
#define TURN_ANGLE_TOLERANCE_RAD 0.020

// Closed-loop sensor capture during pivot:
// - Non-180° turns capture any outgoing line past 0.48 rad (~27.5 deg):
//   seamlessly handles 45°, 60°, 90° corners and Y-junctions!
// - 180° return turns capture strictly within final 0.35 rad & +/-5 mm for zero-error return.
#define TURN_MIN_DEPARTURE_ANGLE_RAD      0.48
#define TURN_SENSOR_CAPTURE_WINDOW_RAD    0.35
#define TURN_SENSOR_CAPTURE_TOLERANCE_MM  7.0
#define TURN_180_CAPTURE_TOLERANCE_MM     5.0
#define TURN_ACQUIRE_FORWARD_SWEEP_MS   550.0

// Encoder direction backlash tolerance (only used in encoder-only fallback)
#define TURN_ENCODER_TOLERANCE_RAD 0.08

// Maximum total turn duration (milliseconds)
#define TURN_MAX_DURATION_MS 5000.0


// ==========================================
// POST-TURN IN-PLACE LINE LOCK & RECOVERY
// ==========================================

#define TURN_ACQUIRE_MAX_ANGULAR_RAD_S      3.2
#define TURN_ACQUIRE_ACCEPT_TOLERANCE_MM    9.0
#define TURN_ACQUIRE_MEASUREMENT_EPSILON_MM 1.0
#define TURN_ACQUIRE_ROW_CONSISTENCY_MM     9.0
#define TURN_ACQUIRE_STABLE_FRAMES          3
#define TURN_ACQUIRE_DIAGNOSTIC_INTERVAL_MS 200.0
// Forward search speed when line is lost during line acquisition (m/s).
// Moving forward while sweeping covers more area and finds the line faster.
// Increased for reliable line re-acquisition after turns.
#define TURN_ACQUIRE_SEARCH_SPEED_M_S       1.00

// Sweep pattern durations (milliseconds) for wider coverage:
// Phase 1: sweep forward direction, Phase 2: sweep reverse, Phase 3: wider forward sweep
#define TURN_ACQUIRE_SWEEP_PHASE1_MS        1000.0
#define TURN_ACQUIRE_SWEEP_PHASE2_MS        1000.0
#define TURN_ACQUIRE_SWEEP_PHASE3_MS        1000.0

// Maximum line acquisition duration (ms) - extended for difficult re-acquisition
#define TURN_ACQUIRE_MAX_DURATION_MS        6000.0

// Maximum angular velocity during line acquisition sweep (rad/s)
// Increased for faster wide-area search after turns.
#define TURN_ACQUIRE_SWEEP_ANGULAR_RAD_S    12.0

// Off-line recovery (strictly in-place rotation back onto line)
#define LINE_RECOVERY_SPEED_M_S       0.03
#define LINE_RECOVERY_MAX_DURATION_MS 1500.0
#define LINE_RECOVERY_MAX_DISTANCE_MM 60.0
#define LINE_RECOVERY_ANGULAR_RAD_S   2.20
#define LINE_RECOVERY_CONFIRM_FRAMES  8

// Post-junction lockout clearance (tight 38 mm supports rapid consecutive turns!)
#define JUNCTION_CLEARANCE_DISTANCE_MM 38.0
#define JUNCTION_REARM_NORMAL_FRAMES    3


#endif
