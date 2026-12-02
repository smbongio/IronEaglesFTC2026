package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

/**
 * Field-tunable values. Flip a motor direction here instead of hunting through
 * OpMode and subsystem classes.
 *
 * Each *_DIR is +1 or -1. It is multiplied into setPower().
 *
 * Intake is open-loop power. Shooter holds ticks/s on the leader encoder; follower
 * copies leader power. Pose is mecanum drive encoders + Control Hub IMU.
 *
 * Gamepad map is {@link #GAMEPAD_CONTROLS}.
 */
public final class TunableValues {
    private TunableValues() {}

    public static final String GAMEPAD_CONTROLS =
            "Gamepad 1 during INIT:\n"
                    + "  B                alliance RED\n"
                    + "  X                alliance BLUE\n"
                    + "  Y                use start pose instead of Auto's final pose\n"
                    + "Gamepad 1 (Driver):\n"
                    + "  Left stick       robot-centric X/Y (up = forward)\n"
                    + "  Right stick X    yaw\n"
                    + "  Back             restore TeleOp start heading (Auto's park heading)\n"
                    + "Gamepad 2 (Operator):\n"
                    + "  RT               hold: shooter forward at target ticks/s\n"
                    + "  RB               hold: shooter reverse at target ticks/s\n"
                    + "  D-pad up         tap: shooter target += 50 ticks/s\n"
                    + "  D-pad down       tap: shooter target -= 50 ticks/s\n"
                    + "  LT               hold: intake forward\n"
                    + "  LB               hold: intake reverse\n"
                    + "  X                hold: hopper to feed; release returns home\n"
                    + "  Y                hold: hopper to reverse feed; release returns home\n"
                    + "  Right stick Y    drawbridge: up raises (1), down lowers (0)";

    public static int FRONT_LEFT_DIR = 1;
    public static int FRONT_RIGHT_DIR = -1;
    public static int BACK_LEFT_DIR = 1;
    public static int BACK_RIGHT_DIR = -1;

    public static int INTAKE_DIR = 1;
    public static int SHOOTER_DIR = 1;
    // Shooter follower on ehPort3 gets ehPort2's power times this. ehPort3 can't be set to
    // REVERSE in software (that would flip the rear pod's encoder), so flip this instead.
    // Check at low speed first: if the two motors fight, the flywheel barely turns and hums.
    public static int SHOOTER_FOLLOW_DIR = -1;

    // Intake has no encoder. Fraction of full motor power while LT/LB is held.
    public static double INTAKE_POWER = 0.75;

    // Shooter: software velocity loop on ehPort2 (ticks/s). Follower copies leader power.
    // KF ≈ 1/1770 from field retune (KF=1/2800 starved around ~55% / ~960 ticks/s).
    // D-pad steps SHOOTER_TARGET_TPS by SHOOTER_TPS_STEP.
    public static double SHOOTER_TARGET_TPS = 1200.0;
    public static double SHOOTER_TPS_STEP = 50.0;
    public static double SHOOTER_KF = 1.0 / 1770.0;
    public static double SHOOTER_KP = 0.001;
    // isAtSpeed when |measured| >= |target| * this fraction.
    public static double SHOOTER_AT_SPEED_FRAC = 0.90;
    public static double SHOOTER_LOG_PERIOD_S = 0.2;

    // Hopper is a REV Smart Servo in angular mode (not continuous). Positions are fixed:
    // home/start = 0.5, feed (X held) = 1.0, reverse (Y held) = 0.0. Release returns to 0.5.
    // Program the servo to angular mode with the SRS tool if it was left continuous.
    public static double HOPPER_HOME_POS = 0.5;
    public static double HOPPER_FEED_POS = 1.0;
    public static double HOPPER_FEED_REVERSE_POS = 0.0;

    // Drawbridge on chServo4. 1 = up, 0 = down. Operator right stick Y maps to position
    // while deflected; releasing the stick holds the last position.
    public static double DRAWBRIDGE_UP_POS = 1.0;
    public static double DRAWBRIDGE_DOWN_POS = 0.0;
    public static double DRAWBRIDGE_STICK_DEADZONE = 0.15;

    // Control Hub IMU mount (from prior working setup): logo toward robot right, USB toward floor.
    public static RevHubOrientationOnRobot.LogoFacingDirection IMU_LOGO_DIRECTION =
            RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
    public static RevHubOrientationOnRobot.UsbFacingDirection IMU_USB_DIRECTION =
            RevHubOrientationOnRobot.UsbFacingDirection.DOWN;

    // Official FTC field frame (BIOBUZZ square, red alliance audience-left):
    // origin at field center, walls at ±72 in. Stand at the Red Wall looking in:
    // +Y toward blue, +X to the right (toward the audience).
    // 18x18 robot, front bumper on the audience wall (the +X wall / cell),
    // near bumper 52 in from the red wall, front faces +X.
    // Start center: X = 72-9 = +63 in, Y = 52+9-72 = -11 in, heading 0°.
    // All field numbers here are for RED. The BIOBUZZ field is rotationally symmetric, so blue
    // is red rotated 180° about field center (see Alliance): (-63, +11, 180°).
    public static double FIELD_SIZE_IN = 144.0;
    public static double ROBOT_SIZE_IN = 18.0;
    public static double START_NEAR_BUMPER_FROM_RED_IN = 52.0;
    public static double START_POSE_X_IN =
            FIELD_SIZE_IN / 2.0 - ROBOT_SIZE_IN / 2.0;
    public static double START_POSE_Y_IN =
            START_NEAR_BUMPER_FROM_RED_IN + ROBOT_SIZE_IN / 2.0 - FIELD_SIZE_IN / 2.0;
    public static double START_HEADING_DEG = 0.0;
    // Cell-down start: same, but front bumper on the far wall (-X), front facing -X.
    public static double START_FAR_POSE_X_IN = -START_POSE_X_IN;
    public static double START_FAR_HEADING_DEG = 180.0;
    // Stick-up is field +Y (toward blue, away from a red-side driver). Odometry heading
    // 0 is field +X (audience), so field-centric drive uses heading minus this.
    // Red-side value; a blue driver at the blue wall uses -90 (see Alliance).
    public static double DRIVE_STICK_ZERO_DEG = 90.0;

    // Sign-preserving square on analog sticks after deadzone. Full stick is still full power.
    public static boolean DRIVE_STICK_SQUARED = true;

    // Cancels dead-wheel motion on axes the driver is not holding. Held axes pass through.
    // Off after 11/21 match: assist was injecting turn while the stick was pure translate,
    // which felt like flipping between field-centric and robot-centric.
    public static boolean DRIVE_ASSIST_ENABLED = false;
    public static double DRIVE_ASSIST_MAX_VEL_MM_S = 2000.0;
    public static double DRIVE_ASSIST_MAX_OMEGA_RAD_S = 3.0;
    public static double DRIVE_ASSIST_TRANSLATION_P = 0.25;
    public static double DRIVE_ASSIST_TRANSLATION_I = 0.0;
    public static double DRIVE_ASSIST_TRANSLATION_D = 0.0;
    public static double DRIVE_ASSIST_ROTATION_P = 0.25;
    public static double DRIVE_ASSIST_ROTATION_I = 0.0;
    public static double DRIVE_ASSIST_ROTATION_D = 0.0;
    public static double DRIVE_ASSIST_I_LIMIT = 0.25;
    public static double DRIVE_ASSIST_MAX_CORRECTION = 0.25;

    // ---------------- Autonomous (red numbers; blue is rotated, see Alliance) ----------------
    // Cell up: start on the audience wall facing the up cell. Cell down: start on the far wall,
    // wait for the partner to tip the hive. Both: back toward the cell, shoot, park.
    public static double AUTO_LENGTH_S = 30.0;
    // 6 in (was 12): full foot put shots into the bottom of the cell.
    public static double AUTO_MOVE_TO_CELL_IN = 6.0;
    public static double AUTO_CELL_DOWN_WAIT_S = 10.0;

    // Blind Auto motion: drive-motor encoders for distance (not dead-wheel pods). Power is
    // open-loop; stop when mean |Δtick| reaches the target. IPS/DPS are safety timeouts only.
    // Auto park uses forward/back + spins only (no strafe) to avoid mecanum roller slip.
    // Ticks/inch: goBILDA-ish 96 mm wheel / ~538 ticks/rev ≈ 45; re-measure on the floor.
    public static double DRIVE_TICKS_PER_INCH = 45.0;
    public static double DRIVE_STRAFE_TICKS_PER_INCH = 52.0;
    // Calibrated 2026-11-28 Auto: encoder "90°" at 25 t/deg was ~157° IMU → ~14 ticks/deg.
    public static double DRIVE_TICKS_PER_DEG = 14.0;
    public static double AUTO_BLIND_DRIVE_POWER = 0.35;
    public static double AUTO_BLIND_FORWARD_IPS = 11.0;
    public static double AUTO_BLIND_STRAFE_IPS = 9.0;
    public static double AUTO_BLIND_TURN_POWER = 0.25;
    public static double AUTO_BLIND_TURN_DPS = 24.0;
    // Give encoder moves this much longer than the IPS estimate before aborting.
    public static double AUTO_BLIND_TIMEOUT_FACTOR = 2.0;
    // While translating in Auto, hold IMU heading to the planned face direction (no strafe).
    // rx = -P * headingErrorDeg, clipped. Start gentle to avoid weave; raise P if it still drifts.
    public static boolean AUTO_HEADING_HOLD = true;
    public static double AUTO_HEADING_P = 0.02;
    public static double AUTO_HEADING_MAX_RX = 0.15;
    public static double AUTO_HEADING_DEADBAND_DEG = 1.5;
    // Auto shoot uses this ticks/s target (TeleOp keeps SHOOTER_TARGET_TPS).
    public static double AUTO_SHOOTER_TARGET_TPS = 1500.0;
    // Auto: hold shooter this long after commanding velocity, then feed.
    public static double AUTO_SPINUP_S = 5.0;
    // Hold the hopper at feed this long in Auto, then return home.
    public static double AUTO_HOPPER_FEED_S = 2.0;
    // Brief wait after commanding home so the servo can reach 0.5 before we drive away.
    public static double AUTO_HOPPER_HOME_S = 0.5;

    // Red loading zone (park): tile A5 on the red wall, 23 in wide x 11 in deep.
    // We park on the zone edge nearest the wall we started on, then inset this many inches
    // toward the zone center so a short odometry miss still leaves us inside the box.
    // Inset 9 in (was 3) for more margin when barely clipping the zone.
    public static double LOADING_ZONE_AUDIENCE_EDGE_X_IN = -24.5;
    public static double LOADING_ZONE_FAR_EDGE_X_IN = -47.5;
    public static double AUTO_PARK_INSET_IN = 9.0;
    // Y the robot drives along to the zone (more negative = closer to red wall / clear of hive).
    // Was -40 → -46 → -52; now -58 (another 6 in toward the parking box).
    // Final Y after wall-square is the field edge (±72); this only moves the X-transit lane.
    public static double AUTO_PARK_LANE_Y_IN = -58.0;
    // Drive to this far short of the field edge (±72), then push into it to square up.
    public static double AUTO_WALL_APPROACH_IN = 3.0;
    public static double AUTO_WALL_SQUARE_POWER = 0.25;
    public static long AUTO_WALL_SQUARE_MS = 600;
    // Robot center X within this of the zone edge counts as parked (still >= 5 in inside).
    public static double AUTO_PARK_TOL_IN = 4.0;

    // Stop moving this long before Autonomous ends.
    public static double AUTO_END_MARGIN_S = 1.0;

    // Park check with the camera. Only X is taken from the camera (the wall touch already
    // fixed Y and heading). No odometry disagreement gate — pods are not trusted for park.
    public static long AUTO_VISION_WINDOW_MS = 1500;
    public static int AUTO_VISION_MIN_FRAMES = 3;
    public static int AUTO_VISION_MAX_TRIES = 3;

    // Camera position fixes in Auto and TeleOp: at most one per interval, using the median of
    // the cell sightings from the last window. Heading always stays with odometry. Sightings
    // are skipped while turning fast (blur), past the max range (noisy), or more than the max
    // jump from odometry (bad reading). Set ENABLED false until the camera mount and cell
    // positions below are measured, or wrong numbers will pull the pose off.
    public static boolean VISION_FIX_ENABLED = true;
    public static double VISION_FIX_INTERVAL_S = 3.0;
    public static double VISION_FIX_WINDOW_S = 1.0;
    public static int VISION_FIX_MIN_SIGHTINGS = 3;
    public static double VISION_FIX_MAX_RANGE_IN = 72.0;
    public static double VISION_FIX_MAX_TURN_DEG_S = 30.0;
    public static double VISION_FIX_MAX_JUMP_IN = 12.0;

    // Camera on the robot: inches in front of the robot center (negative = behind), inches
    // left of center, which way it looks (180 = out the back over the shooter), and its
    // upward tilt. Placeholders until measured.
    public static double CAMERA_FORWARD_IN = -7.0;
    public static double CAMERA_LEFT_IN = 0.0;
    public static double CAMERA_YAW_DEG = 180.0;
    public static double CAMERA_PITCH_DEG = 0.0;

    // Field X/Y of each red cell's tag cluster origin. The SDK has no field positions for
    // BIOBUZZ cells, so these are estimates (cells 18.8 in apart, lined up with our start).
    // Calibrate: park, square on the wall, read CELL SEEN AT on the Driver Hub.
    // Up cell = red audience cell (tags 34-37); down cell = red scoring cell (tags 30-33).
    // Blue cells are these rotated 180 degrees.
    public static double VISION_UP_CELL_X_IN = 9.4;
    public static double VISION_DOWN_CELL_X_IN = -9.4;
    public static double VISION_CELL_Y_IN = -11.0;

    // Hub power logging. Events fire when voltage/current steps past these
    // amounts, or when the rail is below the low threshold.
    public static double POWER_VIN_LOW_V = 11.0;
    public static double POWER_VIN_STEP_V = 0.50;
    public static double POWER_V5_LOW_V = 4.75;
    public static double POWER_V5_STEP_V = 0.15;
    public static double POWER_CURRENT_STEP_A = 2.0;
    // FTC legal pack has a 20A inline fuse. Flag before it blows.
    public static double POWER_PACK_HIGH_A = 18.0;
}
