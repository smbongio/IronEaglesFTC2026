package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.config.Alliance;
import org.firstinspires.ftc.teamcode.config.MatchState;
import org.firstinspires.ftc.teamcode.config.TunableValues;
import org.firstinspires.ftc.teamcode.subsystems.AprilTagVision;
import org.firstinspires.ftc.teamcode.subsystems.CameraPoseCorrector;
import org.firstinspires.ftc.teamcode.subsystems.CellLocalizer;
import org.firstinspires.ftc.teamcode.subsystems.MecanumImuOdometry;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The four Autonomous programs. Plan, in red field numbers (blue is rotated 180°):
 * <ol>
 *   <li>Blind timed reverse toward our cell (shooter/camera on the back).</li>
 *   <li>Cell down only: wait for the partner to tip the hive.</li>
 *   <li>Spin the shooter to Auto ticks/s target, feed hopper, stop the shooter.</li>
 *   <li>Park with forward/back and in-place turns only (no strafe — mecanum slip).
 *       Distance from drive-motor encoders; translates hold IMU heading with a light rx.</li>
 *   <li>Camera check: if our cell's tags are seen, turn–drive–turn to correct X and re-square.</li>
 * </ol>
 * Pose handoff to TeleOp uses mecanum+IMU, snapped by wall square + camera X.
 */
public abstract class IronEaglesAutoBase extends LinearOpMode {

    /** Intake toward alliance wall (red −Y / blue +Y). */
    private static final double PARK_HEADING_RED_DEG = -90.0;
    /** Face field +X while rolling along the park lane. */
    private static final double LANE_HEADING_PLUS_X_RED_DEG = 0.0;
    /** Face field −X while rolling along the park lane. */
    private static final double LANE_HEADING_MINUS_X_RED_DEG = 180.0;

    protected abstract Alliance alliance();

    /** True: start on the audience wall facing the up cell. False: far wall, wait for the tip. */
    protected abstract boolean cellUp();

    private final ElapsedTime matchTimer = new ElapsedTime();
    private IronEaglesHardware robot;
    private MecanumImuOdometry odometry;
    private AprilTagVision vision;
    private CellLocalizer cells;
    private final CameraPoseCorrector cameraFix = new CameraPoseCorrector();
    private Alliance side;
    private String program;
    private String step = "INIT";
    /** Last commanded park X in red inches; used after wall square / camera fix. */
    private double plannedRedParkX;
    /** Planned red-frame heading for blind turns (not read back from pods). */
    private double plannedHeadingRedDeg;

    @Override
    public void runOpMode() {
        side = alliance();
        boolean up = cellUp();
        program = side + (up ? " CELL UP" : " CELL DOWN");
        RobotLog.i("OpMode Initializing: Auto %s", program);

        double redStartX = up ? TunableValues.START_POSE_X_IN : TunableValues.START_FAR_POSE_X_IN;
        double redStartY = TunableValues.START_POSE_Y_IN;
        double redStartH = up ? TunableValues.START_HEADING_DEG : TunableValues.START_FAR_HEADING_DEG;

        robot = new IronEaglesHardware();
        robot.init(hardwareMap);
        odometry = new MecanumImuOdometry(hardwareMap,
                robot.frontLeft, robot.frontRight, robot.backLeft, robot.backRight,
                side.x(redStartX), side.y(redStartY), side.heading(redStartH));
        vision = new AprilTagVision(hardwareMap, robot.camera);
        cells = new CellLocalizer();
        MatchState.alliance = side;
        MatchState.clearAutoPose();
        robot.getLed().setAlliance(side);

        String startWall = (up == (side == Alliance.RED)) ? "AUDIENCE" : "FAR";
        while (opModeInInit()) {
            odometry.update();
            robot.getHopper().goHome();
            List<AprilTagDetection> detections = vision.sample();
            telemetry.addData("PROGRAM", program);
            telemetry.addData("HOPPER POS", "%.2f (home 0.50)", robot.getHopper().getCommandedPosition());
            telemetry.addData("PLACE ROBOT", "intake bumper on %s wall, side bumper 52 in from %s wall",
                    startWall, side);
            telemetry.addData("START POSE", "X %.1f Y %.1f heading %.1f",
                    side.x(redStartX), side.y(redStartY), side.heading(redStartH));
            telemetry.addData("ODOMETRY", odometry.isPresent() ? "mecanum+IMU" : "MISSING");
            telemetry.addData("CAMERA", vision.getCameraStateName());
            addCellSeenTelemetry(detections);
            if (!robot.missingDevices.isEmpty()) {
                telemetry.addData("MISSING", String.join(", ", robot.missingDevices));
            }
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) {
            vision.close();
            return;
        }

        matchTimer.reset();
        RobotLog.i("[AUTO] %s started at X=%.1f Y=%.1f heading=%.1f", program,
                side.x(redStartX), side.y(redStartY), side.heading(redStartH));
        try {
            robot.getHopper().goHome();
            plannedHeadingRedDeg = redStartH;
            double redShootX = redStartX + (up ? -1.0 : 1.0) * TunableValues.AUTO_MOVE_TO_CELL_IN;
            setStep("MOVE TO CELL");
            // Shooter/camera face the cell: robot-reverse with IMU heading hold.
            blindDrive(0.0, -TunableValues.AUTO_BLIND_DRIVE_POWER, TunableValues.AUTO_MOVE_TO_CELL_IN);

            if (!up) {
                setStep("WAIT FOR TIP");
                waitSeconds(TunableValues.AUTO_CELL_DOWN_WAIT_S);
            }
            shoot();

            // Audience start: edge -24.5, further in is more negative. Far start: edge -47.5,
            // further in is more positive. Blue gets the same red numbers rotated by Alliance.
            plannedRedParkX = up
                    ? TunableValues.LOADING_ZONE_AUDIENCE_EDGE_X_IN - TunableValues.AUTO_PARK_INSET_IN
                    : TunableValues.LOADING_ZONE_FAR_EDGE_X_IN + TunableValues.AUTO_PARK_INSET_IN;
            park(redStartH, redShootX, plannedRedParkX);
            checkParkWithCamera(plannedRedParkX);

            while (opModeIsActive()) {
                updateRobot();
                writeTelemetry(null);
            }
        } finally {
            robot.getDrivetrain().stop();
            robot.getShooter().stop();
            robot.getShooter().update();
            robot.getHopper().goHome();
            vision.close();
            if (MatchState.hasAutoPose) {
                RobotLog.i("[AUTO] %s ended (%s) at FIELD X=%.1f Y=%.1f heading=%.1f", program, step,
                        MatchState.autoXIn, MatchState.autoYIn, MatchState.autoHeadingDeg);
            }
        }
    }

    private void shoot() {
        // Use Auto-only ticks/s so TeleOp's SHOOTER_TARGET_TPS default stays unchanged.
        double teleOpTarget = TunableValues.SHOOTER_TARGET_TPS;
        TunableValues.SHOOTER_TARGET_TPS = TunableValues.AUTO_SHOOTER_TARGET_TPS;
        try {
            setStep("SPIN UP");
            robot.getShooter().runShooter(1.0);
            RobotLog.i("[AUTO] Shooter commanded %.0f ticks/s; waiting %.2f s before feed",
                    TunableValues.SHOOTER_TARGET_TPS, TunableValues.AUTO_SPINUP_S);
            ElapsedTime spin = new ElapsedTime();
            while (opModeIsActive()
                    && spin.seconds() < TunableValues.AUTO_SPINUP_S
                    && timeLeft() > TunableValues.AUTO_END_MARGIN_S) {
                updateRobot();
                writeTelemetry(null);
            }

            setStep("HOPPER FEED");
            robot.getHopper().goFeed();
            waitSeconds(TunableValues.AUTO_HOPPER_FEED_S);

            setStep("HOPPER HOME");
            robot.getHopper().goHome();
            waitSeconds(TunableValues.AUTO_HOPPER_HOME_S);

            robot.getShooter().stop();
            robot.getShooter().update();
        } finally {
            TunableValues.SHOOTER_TARGET_TPS = teleOpTarget;
        }
    }

    /**
     * Park with forward/back + spins only (no strafe). Plan in red inches/degrees; blue is
     * the same robot-relative sequence after Alliance maps the start pose.
     * <ol>
     *   <li>Turn to park heading (intake toward alliance wall).</li>
     *   <li>Drive forward to the park-lane Y.</li>
     *   <li>Turn to face along ±X, drive forward to park X, turn back to park heading.</li>
     *   <li>Drive forward to the wall and square.</li>
     * </ol>
     */
    private void park(double redStartHeading, double redShootX, double redParkX) {
        plannedHeadingRedDeg = redStartHeading;

        setStep("FACE PARK HEADING");
        faceRedHeading(PARK_HEADING_RED_DEG);

        double toLaneIn = Math.abs(TunableValues.AUTO_PARK_LANE_Y_IN - TunableValues.START_POSE_Y_IN);
        setStep("TO PARK LANE");
        driveForward(toLaneIn);

        // Along the lane: face the field ±X we need, roll forward, then face the wall again.
        double alongIn = Math.abs(redParkX - redShootX);
        double laneHeading = redParkX >= redShootX
                ? LANE_HEADING_PLUS_X_RED_DEG
                : LANE_HEADING_MINUS_X_RED_DEG;
        setStep("FACE ALONG LANE");
        faceRedHeading(laneHeading);
        setStep("ALONG PARK LANE");
        driveForward(alongIn);
        setStep("FACE PARK HEADING");
        faceRedHeading(PARK_HEADING_RED_DEG);

        approachAndSquare();
    }

    private void approachAndSquare() {
        double toWallIn = Math.abs((redWallY() + TunableValues.AUTO_WALL_APPROACH_IN)
                - TunableValues.AUTO_PARK_LANE_Y_IN);
        setStep("TO LOADING ZONE");
        driveForward(toWallIn);
        squareOnWall();
    }

    /** Pushes the intake bumper into the alliance wall, then sets pose from the wall + plan. */
    private void squareOnWall() {
        if (timeLeft() < TunableValues.AUTO_END_MARGIN_S) {
            return;
        }
        setStep("SQUARE ON WALL");
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < TunableValues.AUTO_WALL_SQUARE_MS) {
            robot.getDrivetrain().drive(0.0, TunableValues.AUTO_WALL_SQUARE_POWER, 0.0);
            updateRobot();
            writeTelemetry(null);
        }
        robot.getDrivetrain().stop();
        if (!opModeIsActive()) {
            return;
        }
        if (odometry.isPresent()) {
            odometry.setPoseInches(side.x(plannedRedParkX), side.y(redWallY()),
                    side.heading(PARK_HEADING_RED_DEG));
            cameraFix.discardSightings();
            savePose();
        }
        RobotLog.i("[AUTO] Squared on wall: assumed X=%.1f Y=%.1f heading=%.1f",
                side.x(plannedRedParkX), side.y(redWallY()), side.heading(PARK_HEADING_RED_DEG));
    }

    private void checkParkWithCamera(double redParkX) {
        if (!vision.isPresent()) {
            setStep("PARKED (camera not used)");
            return;
        }
        for (int attempt = 1; attempt <= TunableValues.AUTO_VISION_MAX_TRIES && opModeIsActive(); attempt++) {
            if (timeLeft() < TunableValues.AUTO_END_MARGIN_S + TunableValues.AUTO_VISION_WINDOW_MS / 1000.0) {
                setStep("PARKED (out of time for camera)");
                return;
            }
            setStep("CAMERA CHECK " + attempt);
            Double fieldX = visionFieldX();
            if (fieldX == null) {
                setStep("PARKED (camera not used)");
                return;
            }
            double redX = side.x(fieldX);
            if (odometry.isPresent()) {
                odometry.setPoseInches(fieldX, side.y(redWallY()), side.heading(PARK_HEADING_RED_DEG));
                cameraFix.discardSightings();
                savePose();
            }
            if (Math.abs(redX - redParkX) <= TunableValues.AUTO_PARK_TOL_IN) {
                setStep("PARKED (camera confirmed)");
                RobotLog.i("[AUTO] Camera confirms park: X=%.1f (target %.1f)", fieldX, side.x(redParkX));
                return;
            }
            double errRed = redX - redParkX;
            RobotLog.i("[AUTO] Camera says X=%.1f, target %.1f (err %.1f red-in): turn-drive-turn",
                    fieldX, side.x(redParkX), errRed);
            setStep("CAMERA FIX " + attempt);
            // Too far +X → face −X and drive; too far −X → face +X and drive. No strafe.
            double laneHeading = errRed > 0.0
                    ? LANE_HEADING_MINUS_X_RED_DEG
                    : LANE_HEADING_PLUS_X_RED_DEG;
            plannedHeadingRedDeg = PARK_HEADING_RED_DEG;
            faceRedHeading(laneHeading);
            driveForward(Math.abs(errRed));
            faceRedHeading(PARK_HEADING_RED_DEG);
            squareOnWall();
        }
        setStep("PARKED (camera tries used up)");
    }

    /** Turn in place from {@link #plannedHeadingRedDeg} to a red-frame heading. */
    private void faceRedHeading(double redHeadingDeg) {
        double turnCcw = wrapDegrees(redHeadingDeg - plannedHeadingRedDeg);
        RobotLog.i("[AUTO] %s face red h %.1f -> %.1f (turn %.1f deg CCW)",
                step, plannedHeadingRedDeg, redHeadingDeg, turnCcw);
        blindTurn(turnCcw);
        plannedHeadingRedDeg = redHeadingDeg;
    }

    /** Robot-forward only (no strafe). Distance from drive-motor encoders. */
    private void driveForward(double inches) {
        if (inches <= 0.0) {
            return;
        }
        blindDrive(0.0, TunableValues.AUTO_BLIND_DRIVE_POWER, inches);
    }

    /**
     * Median robot field X from our cell's tags, using assumed park heading (not dead wheels).
     */
    private Double visionFieldX() {
        List<Double> xs = new ArrayList<>();
        long lastFrame = -1;
        double assumeH = side.heading(PARK_HEADING_RED_DEG);
        ElapsedTime window = new ElapsedTime();
        while (opModeIsActive() && window.milliseconds() < TunableValues.AUTO_VISION_WINDOW_MS) {
            updateRobot();
            List<AprilTagDetection> detections = vision.sample();
            if (!detections.isEmpty() && detections.get(0).frameAcquisitionNanoTime != lastFrame) {
                lastFrame = detections.get(0).frameAcquisitionNanoTime;
                for (CellLocalizer.Sighting s : cells.sightings(detections, assumeH)) {
                    xs.add(s.robotXIn());
                }
            }
            writeTelemetry(detections);
            sleep(10);
        }
        if (xs.size() < TunableValues.AUTO_VISION_MIN_FRAMES) {
            RobotLog.i("[AUTO] Camera saw our cell in %d frames (need %d); skipping fix.",
                    xs.size(), TunableValues.AUTO_VISION_MIN_FRAMES);
            return null;
        }
        Collections.sort(xs);
        double median = xs.get(xs.size() / 2);
        RobotLog.i("[AUTO] Camera X=%.1f from %d sightings (assumed h=%.1f)", median, xs.size(), assumeH);
        return median;
    }

    /**
     * Robot-centric translate using drive-motor encoders for distance (not dead wheels).
     * Time from IPS is only a safety timeout. When {@link TunableValues#AUTO_HEADING_HOLD}
     * is on, applies a light IMU rx to hold {@link #plannedHeadingRedDeg} (field frame via
     * {@link Alliance#heading}).
     */
    private void blindDrive(double x, double y, double inches) {
        if (inches <= 0.0 || !opModeIsActive()) {
            return;
        }
        double power = Math.hypot(x, y);
        if (power < 1e-3) {
            return;
        }
        boolean strafe = Math.abs(x) >= Math.abs(y);
        double ticksPerInch = strafe
                ? TunableValues.DRIVE_STRAFE_TICKS_PER_INCH
                : TunableValues.DRIVE_TICKS_PER_INCH;
        double nominalIps = strafe ? TunableValues.AUTO_BLIND_STRAFE_IPS : TunableValues.AUTO_BLIND_FORWARD_IPS;
        double ips = nominalIps * (power / TunableValues.AUTO_BLIND_DRIVE_POWER);
        double timeoutS = (inches / Math.max(ips, 0.1)) * TunableValues.AUTO_BLIND_TIMEOUT_FACTOR;
        int[] start = robot.getDrivetrain().getWheelPositions();
        double holdFieldDeg = side.heading(plannedHeadingRedDeg);
        boolean hold = TunableValues.AUTO_HEADING_HOLD && odometry.isPresent() && !strafe;
        RobotLog.i("[AUTO] %s encoder %s %.1f in at (x=%.2f y=%.2f) holdH=%.1f timeout %.2f s (%.0f ticks/in)",
                step, strafe ? "strafe" : "drive", inches, x, y, holdFieldDeg, timeoutS, ticksPerInch);
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime holdLog = new ElapsedTime();
        double traveled = 0.0;
        while (opModeIsActive() && timer.seconds() < timeoutS
                && timeLeft() > TunableValues.AUTO_END_MARGIN_S) {
            double rx = 0.0;
            if (hold) {
                double errDeg = wrapDegrees(holdFieldDeg - odometry.getHeadingDegrees());
                if (Math.abs(errDeg) >= TunableValues.AUTO_HEADING_DEADBAND_DEG) {
                    // Same sign convention as blindTurn: +CCW error → negative rx.
                    rx = Range.clip(-TunableValues.AUTO_HEADING_P * errDeg,
                            -TunableValues.AUTO_HEADING_MAX_RX,
                            TunableValues.AUTO_HEADING_MAX_RX);
                }
                if (holdLog.seconds() >= 0.5) {
                    RobotLog.i("[AUTO] %s heading hold want=%.1f imu=%.1f err=%.1f rx=%.2f",
                            step, holdFieldDeg, odometry.getHeadingDegrees(), errDeg, rx);
                    holdLog.reset();
                }
            }
            robot.getDrivetrain().drive(x, y, rx);
            updateRobot();
            traveled = robot.getDrivetrain().meanAbsTravelInches(start, ticksPerInch);
            if (traveled >= inches) {
                break;
            }
            writeTelemetry(null);
        }
        robot.getDrivetrain().stop();
        RobotLog.i("[AUTO] %s encoder %s done: %.1f / %.1f in in %.2f s (imuH=%.1f wantH=%.1f)",
                step, strafe ? "strafe" : "drive", traveled, inches, timer.seconds(),
                odometry.isPresent() ? odometry.getHeadingDegrees() : Double.NaN, holdFieldDeg);
    }

    /**
     * In-place turn using mean |drive-encoder| travel. {@code degreesCcw} positive = CCW.
     */
    private void blindTurn(double degreesCcw) {
        if (Math.abs(degreesCcw) < 0.5 || !opModeIsActive()) {
            return;
        }
        double power = TunableValues.AUTO_BLIND_TURN_POWER;
        double rx = -Math.copySign(power, degreesCcw);
        double targetIn = Math.abs(degreesCcw); // measured via ticks/deg as "inches" helper scale
        double timeoutS = (Math.abs(degreesCcw) / Math.max(TunableValues.AUTO_BLIND_TURN_DPS, 1.0))
                * TunableValues.AUTO_BLIND_TIMEOUT_FACTOR;
        int[] start = robot.getDrivetrain().getWheelPositions();
        double ticksPerDeg = TunableValues.DRIVE_TICKS_PER_DEG;
        RobotLog.i("[AUTO] %s encoder turn %.1f deg CCW at rx=%.2f timeout %.2f s (%.0f ticks/deg)",
                step, degreesCcw, rx, timeoutS, ticksPerDeg);
        ElapsedTime timer = new ElapsedTime();
        double turnedDeg = 0.0;
        while (opModeIsActive() && timer.seconds() < timeoutS
                && timeLeft() > TunableValues.AUTO_END_MARGIN_S) {
            robot.getDrivetrain().drive(0.0, 0.0, rx);
            updateRobot();
            turnedDeg = robot.getDrivetrain().meanAbsTickDelta(start) / ticksPerDeg;
            if (turnedDeg >= targetIn) {
                break;
            }
            writeTelemetry(null);
        }
        robot.getDrivetrain().stop();
        RobotLog.i("[AUTO] %s encoder turn done: %.1f / %.1f deg in %.2f s",
                step, turnedDeg, Math.abs(degreesCcw), timer.seconds());
    }

    private void waitSeconds(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            updateRobot();
            writeTelemetry(null);
        }
    }

    private void setStep(String newStep) {
        step = newStep;
        RobotLog.i("[AUTO] %.1f s: %s", matchTimer.seconds(), step);
    }

    private double timeLeft() {
        return TunableValues.AUTO_LENGTH_S - matchTimer.seconds();
    }

    /** Field-edge Y on the red wall (−72). Blue maps to +72. Drive into this edge to square. */
    private static double redWallY() {
        return -TunableValues.FIELD_SIZE_IN / 2.0;
    }

    private void writeTelemetry(List<AprilTagDetection> detections) {
        odometry.logOdometryDiagnostics();
        robot.getDrivetrain().logWheelDiagnostics();
        telemetry.addData("PROGRAM", program);
        telemetry.addData("STEP", step);
        telemetry.addData("TIME LEFT", "%.1f", timeLeft());
        telemetry.addData("FIELD X IN", "%.1f", odometry.getPosXMm() / 25.4);
        telemetry.addData("FIELD Y IN", "%.1f", odometry.getPosYMm() / 25.4);
        telemetry.addData("HEADING DEGREES", "%.1f", odometry.getHeadingDegrees());
        telemetry.addData("PARK PLAN X", "%.1f", side.x(plannedRedParkX));
        telemetry.addData("HOPPER POS", "%.2f", robot.getHopper().getCommandedPosition());
        telemetry.addData("SHOOTER", "set=%.0f now=%.0f power=%.0f%%",
                robot.getShooter().getTargetTps(),
                robot.getShooter().getMeasuredTps(),
                Math.abs(robot.getShooter().getAppliedPower()) * 100.0);
        if (detections != null) {
            addCellSeenTelemetry(detections);
        }
        telemetry.update();
    }

    /** Where the camera puts our cells if the odometry pose is right. Use to calibrate VISION_*_CELL_*. */
    private void addCellSeenTelemetry(List<AprilTagDetection> detections) {
        List<CellLocalizer.Sighting> seen = cells.sightings(detections, odometry.getHeadingDegrees());
        if (seen.isEmpty()) {
            telemetry.addData("CELL SEEN AT", "-");
            return;
        }
        double rx = odometry.getPosXMm() / 25.4;
        double ry = odometry.getPosYMm() / 25.4;
        for (CellLocalizer.Sighting s : seen) {
            telemetry.addData("CELL SEEN AT", "%s X %.1f Y %.1f", s.clusterName,
                    rx + s.fieldDxIn, ry + s.fieldDyIn);
        }
    }

    /** Once per loop: mecanum+IMU pose, shooter update, wheel logs, TeleOp pose handoff. */
    private void updateRobot() {
        odometry.update();
        robot.getShooter().update();
        robot.getDrivetrain().logWheelDiagnostics();
        savePose();
    }

    private void savePose() {
        if (!odometry.isPresent()) {
            return;
        }
        MatchState.saveAutoPose(odometry.getPosXMm() / 25.4, odometry.getPosYMm() / 25.4,
                odometry.getHeadingDegrees());
    }

    private static double wrapDegrees(double heading) {
        while (heading > 180.0) {
            heading -= 360.0;
        }
        while (heading <= -180.0) {
            heading += 360.0;
        }
        return heading;
    }
}
