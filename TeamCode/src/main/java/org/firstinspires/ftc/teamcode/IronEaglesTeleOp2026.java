package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.config.Alliance;
import org.firstinspires.ftc.teamcode.config.MatchState;
import org.firstinspires.ftc.teamcode.config.TunableValues;
import org.firstinspires.ftc.teamcode.subsystems.AprilTagVision;
import org.firstinspires.ftc.teamcode.subsystems.CameraPoseCorrector;
import org.firstinspires.ftc.teamcode.subsystems.HardwareHealthMonitor;
import org.firstinspires.ftc.teamcode.subsystems.MecanumImuOdometry;

@TeleOp(name = "IronEaglesTeleOp2026", group = "TeleOp")
public class IronEaglesTeleOp2026 extends LinearOpMode {

    private final IronEaglesHardware robot = new IronEaglesHardware();
    private MecanumImuOdometry odometry;
    private AprilTagVision vision;
    private final CameraPoseCorrector cameraFix = new CameraPoseCorrector();
    private HardwareHealthMonitor hardwareHealth;
    private Alliance alliance;
    private boolean useAutoPose;

    private boolean wasFlywheelRunning = false;
    private boolean wasManualDriving = false;
    private boolean wasIntakeRunning = false;
    private boolean wasHopperRunning = false;
    private boolean wasGp2DpadUp = false;
    private boolean wasGp2DpadDown = false;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime loopWindowTimer = new ElapsedTime();
    private double loopWindowSumMs = 0.0;
    private double loopWindowMaxMs = 0.0;
    private int loopWindowCount = 0;
    private String loopLine = "-";

    @Override
    public void runOpMode() {
        RobotLog.i("OpMode Initializing: IronEaglesTeleOp2026");

        robot.init(hardwareMap);
        alliance = MatchState.alliance;
        useAutoPose = alliance != null && MatchState.hasAutoPose;
        Alliance startSide = alliance != null ? alliance : Alliance.RED;
        odometry = new MecanumImuOdometry(hardwareMap,
                robot.frontLeft, robot.frontRight, robot.backLeft, robot.backRight,
                startSide.startXIn(), startSide.startYIn(), startSide.startHeadingDeg());
        vision = new AprilTagVision(hardwareMap, robot.camera);
        vision.sample();
        hardwareHealth = new HardwareHealthMonitor(hardwareMap, robot, odometry, vision);
        hardwareHealth.update();
        telemetry.setMsTransmissionInterval(100);
        robot.getLed().setAlliance(alliance);
        RobotLog.i("[ALLIANCE] init: %s%s", alliance != null ? alliance : "NOT SET",
                useAutoPose ? " (from Autonomous, with its final pose)" : "");

        if (robot.missingDevices.isEmpty()) {
            RobotLog.i("Hardware Map Initialization Complete: All devices found.");
        } else {
            RobotLog.w("Hardware Map Initialization Warning: Missing devices -> %s",
                    String.join(", ", robot.missingDevices));
        }

        RobotLog.i("[CONTROLS]\n%s", TunableValues.GAMEPAD_CONTROLS);
        while (opModeInInit()) {
            if (gamepad1.bWasPressed()) {
                chooseAlliance(Alliance.RED);
            } else if (gamepad1.xWasPressed()) {
                chooseAlliance(Alliance.BLUE);
            }
            if (gamepad1.yWasPressed() && useAutoPose) {
                useAutoPose = false;
                RobotLog.i("[ALLIANCE] Auto pose discarded; using %s start pose.", alliance);
            }
            robot.getHopper().goHome();
            writeInitTelemetry();
            sleep(20);
        }
        if (isStopRequested()) {
            robot.getLed().close();
            hardwareHealth.close();
            return;
        }
        applyAllianceAtStart();
        robot.getHopper().goHome();
        RobotLog.i("OpMode Started: Match timer running. alliance=%s heading=%.1f hopper=%.2f",
                alliance, odometry.getHeadingDegrees(), robot.getHopper().getCommandedPosition());

        loopTimer.reset();
        loopWindowTimer.reset();
        try {
            while (opModeIsActive()) {
                updateLoopTime();
                odometry.update();
                cameraFix.update(odometry, vision.sample());
                hardwareHealth.update();

                if (gamepad1.backWasPressed()) {
                    odometry.resetHeading();
                    cameraFix.discardSightings();
                }

                double rawY  = -gamepad1.left_stick_y;
                double rawX  =  gamepad1.left_stick_x;
                double rawRx =  gamepad1.right_stick_x;
                double y  = squareStick(Math.abs(rawY)  > 0.05 ? rawY  : 0.0);
                double x  = squareStick(Math.abs(rawX)  > 0.05 ? rawX  : 0.0);
                double rx = squareStick(Math.abs(rawRx) > 0.05 ? rawRx : 0.0);

                updateSpeedTargets();
                driveRobotCentric(x, y, rx);
                updateIntake();
                updateShooter();
                updateHopper();
                updateDrawbridge();

                robot.getDrivetrain().logWheelDiagnostics();
                odometry.logOdometryDiagnostics();
                writeTelemetry();
            }
        } finally {
            robot.getLed().close();
            hardwareHealth.close();
        }
    }

    /** Stick-up = robot forward, stick-right = strafe right, regardless of field heading. */
    private void driveRobotCentric(double x, double y, double rx) {
        boolean isManualDriving = (x != 0 || y != 0 || rx != 0);
        if (isManualDriving && !wasManualDriving) {
            RobotLog.i("[MANUAL DRIVETRAIN] Joysticks engaged -> Y: %.2f | X: %.2f | Rot: %.2f heading: %.1f",
                    y, x, rx, odometry.getHeadingDegrees());
            wasManualDriving = true;
        } else if (!isManualDriving && wasManualDriving) {
            RobotLog.i("[MANUAL DRIVETRAIN] Joysticks released -> Drivetrain stopped.");
            wasManualDriving = false;
        }
        robot.getDrivetrain().drive(x, y, rx);
    }

    private void updateIntake() {
        if (gamepad2.left_trigger > 0.2) {
            logIntakeStart("forward");
            robot.getIntake().runIntake(1.0);
        } else if (gamepad2.left_bumper) {
            logIntakeStart("reverse");
            robot.getIntake().runIntake(-1.0);
        } else {
            if (wasIntakeRunning) {
                RobotLog.i("[MANUAL INTAKE] Released -> Intake stopped.");
                wasIntakeRunning = false;
            }
            robot.getIntake().stop();
        }
    }

    private void logIntakeStart(String direction) {
        if (!wasIntakeRunning) {
            RobotLog.i("[MANUAL INTAKE] %s at %.0f%% power.",
                    direction, TunableValues.INTAKE_POWER * 100.0);
            wasIntakeRunning = true;
        }
    }

    private void updateShooter() {
        if (gamepad2.right_trigger > 0.2) {
            logShooterStart("forward");
            robot.getShooter().runShooter(1.0);
        } else if (gamepad2.right_bumper) {
            logShooterStart("reverse");
            robot.getShooter().runShooter(-1.0);
        } else {
            if (wasFlywheelRunning) {
                RobotLog.i("[FLYWHEEL] Released -> Shooter stopped.");
                wasFlywheelRunning = false;
            }
            robot.getShooter().stop();
        }
        robot.getShooter().update();
    }

    private void logShooterStart(String direction) {
        if (!wasFlywheelRunning) {
            RobotLog.i("[FLYWHEEL] Manual %s at %.0f ticks/s.",
                    direction, TunableValues.SHOOTER_TARGET_TPS);
            wasFlywheelRunning = true;
        }
    }

    private void updateHopper() {
        if (gamepad2.x) {
            if (!wasHopperRunning) {
                RobotLog.i("[HOPPER] X held -> feed pos %.2f (set=%.0f now=%.0f)",
                        TunableValues.HOPPER_FEED_POS,
                        robot.getShooter().getTargetTps(), robot.getShooter().getMeasuredTps());
                wasHopperRunning = true;
            }
            robot.getHopper().goFeed();
        } else if (gamepad2.y) {
            if (!wasHopperRunning) {
                RobotLog.i("[HOPPER] Y held -> reverse feed pos %.2f (set=%.0f now=%.0f)",
                        TunableValues.HOPPER_FEED_REVERSE_POS,
                        robot.getShooter().getTargetTps(), robot.getShooter().getMeasuredTps());
                wasHopperRunning = true;
            }
            robot.getHopper().goFeedReverse();
        } else {
            if (wasHopperRunning) {
                RobotLog.i("[HOPPER] Released -> home pos %.2f", TunableValues.HOPPER_HOME_POS);
                wasHopperRunning = false;
            }
            robot.getHopper().goHome();
        }
    }

    /** Gamepad 2 right stick Y: up → 1 (raised), down → 0 (lowered). Center holds last position. */
    private void updateDrawbridge() {
        double stick = -gamepad2.right_stick_y;
        if (Math.abs(stick) < TunableValues.DRAWBRIDGE_STICK_DEADZONE) {
            return;
        }
        double position = (stick + 1.0) / 2.0;
        robot.getDrawbridge().setPosition(position);
    }

    private void updateSpeedTargets() {
        if (gamepad2.dpad_up && !wasGp2DpadUp) {
            bumpShooterTarget(TunableValues.SHOOTER_TPS_STEP);
        } else if (gamepad2.dpad_down && !wasGp2DpadDown) {
            bumpShooterTarget(-TunableValues.SHOOTER_TPS_STEP);
        }
        wasGp2DpadUp = gamepad2.dpad_up;
        wasGp2DpadDown = gamepad2.dpad_down;
    }

    private static void bumpShooterTarget(double delta) {
        TunableValues.SHOOTER_TARGET_TPS = Math.max(0.0, TunableValues.SHOOTER_TARGET_TPS + delta);
        RobotLog.i("[SHOOTER TARGET] %.0f ticks/s", TunableValues.SHOOTER_TARGET_TPS);
    }

    private void chooseAlliance(Alliance chosen) {
        if (chosen == alliance) {
            return;
        }
        if (useAutoPose) {
            useAutoPose = false;
            RobotLog.i("[ALLIANCE] Auto pose discarded (it was for %s).", alliance);
        }
        alliance = chosen;
        robot.getLed().setAlliance(alliance);
        RobotLog.i("[ALLIANCE] Driver chose %s.", alliance);
    }

    private void applyAllianceAtStart() {
        if (alliance == null) {
            alliance = Alliance.RED;
            RobotLog.w("[ALLIANCE] None chosen before start; defaulting to RED.");
        }
        MatchState.alliance = alliance;
        if (useAutoPose) {
            odometry.setPoseInches(MatchState.autoXIn, MatchState.autoYIn, MatchState.autoHeadingDeg);
        } else {
            odometry.setPoseInches(alliance.startXIn(), alliance.startYIn(), alliance.startHeadingDeg());
        }
        MatchState.clearAutoPose();
        robot.getLed().setAlliance(alliance);
    }

    private void writeInitTelemetry() {
        if (alliance == null) {
            telemetry.addData("ALLIANCE", "NOT SET - press B (RED) or X (BLUE)");
        } else {
            telemetry.addData("ALLIANCE", "%s   (B = RED, X = BLUE)", alliance);
        }
        if (useAutoPose) {
            telemetry.addData("START POSE", "from Auto: X %.1f Y %.1f heading %.1f  (Y = use start)",
                    MatchState.autoXIn, MatchState.autoYIn, MatchState.autoHeadingDeg);
        } else {
            Alliance side = alliance != null ? alliance : Alliance.RED;
            telemetry.addData("START POSE", "%s start: X %.1f Y %.1f heading %.1f",
                    side, side.startXIn(), side.startYIn(), side.startHeadingDeg());
        }
        telemetry.addData("HOPPER POS", "%.2f (should be 0.50 at rest)",
                robot.getHopper().getCommandedPosition());
        if (robot.missingDevices.isEmpty()) {
            telemetry.addData("STATUS", "Initialized - All devices found!");
        } else {
            telemetry.addData("WARNING", "Initialized with missing config devices!");
            telemetry.addData("MISSING", String.join(", ", robot.missingDevices));
        }
        telemetry.update();
    }

    private void writeTelemetry() {
        telemetry.addData("ALLIANCE", alliance);
        telemetry.addData("FIELD X IN", poseInches(true));
        telemetry.addData("FIELD Y IN", poseInches(false));
        telemetry.addData("DRIVE TICKS", "FL %s FR %s BL %s BR %s",
                podTicks(odometry.getLeftTicks()), podTicks(odometry.getRightTicks()),
                podTicks(odometry.getRearTicks()), podTicks(odometry.getBrTicks()));
        telemetry.addData("HEADING DEGREES", headingLine());
        telemetry.addData("TOTAL TURN DEGREES", totalTurnLine());
        telemetry.addData("CAMERA FIX", cameraFix.getStatus());
        telemetry.addData("HOPPER POS", "%.2f (0.5 home / 1 feed / 0 reverse)",
                robot.getHopper().getCommandedPosition());
        telemetry.addData("DRAWBRIDGE POS", "%.2f (1 up / 0 down)",
                robot.getDrawbridge().getCommandedPosition());
        telemetry.addData("SHOOTER", "set=%.0f now=%.0f power=%.0f%% %s",
                robot.getShooter().isRunning()
                        ? robot.getShooter().getTargetTps()
                        : TunableValues.SHOOTER_TARGET_TPS,
                robot.getShooter().getMeasuredTps(),
                Math.abs(robot.getShooter().getAppliedPower()) * 100.0,
                robot.getShooter().isRunning()
                        ? (robot.getShooter().isAtSpeed() ? "READY" : "SPINNING_UP")
                        : "OFF");
        telemetry.addData("INTAKE POWER", "%.0f%%",
                Math.abs(robot.getIntake().getAppliedPower()) * 100.0);
        telemetry.addData("BATTERY V", batteryLine());
        telemetry.addData("LOOP MS", loopLine);
        telemetry.addData("ERRORS", errorLine());
        telemetry.update();
    }

    private String poseInches(boolean x) {
        if (!odometry.isPresent()) {
            return "MISSING";
        }
        double mm = x ? odometry.getPosXMm() : odometry.getPosYMm();
        return String.format("%.1f", mm / 25.4);
    }

    private String podTicks(int ticks) {
        if (!odometry.isPresent()) {
            return "MISSING";
        }
        return Integer.toString(ticks);
    }

    private String headingLine() {
        if (!odometry.isPresent()) {
            return "MISSING";
        }
        return String.format("%.1f", odometry.getHeadingDegrees());
    }

    private String totalTurnLine() {
        if (!odometry.isPresent()) {
            return "MISSING";
        }
        return String.format("%.1f", odometry.getTotalTurnDegrees());
    }

    private String batteryLine() {
        double volts = hardwareHealth.getBatteryVolts();
        return Double.isNaN(volts) ? "-" : String.format("%.2f", volts);
    }

    private void updateLoopTime() {
        double ms = loopTimer.milliseconds();
        loopTimer.reset();
        loopWindowSumMs += ms;
        loopWindowMaxMs = Math.max(loopWindowMaxMs, ms);
        loopWindowCount++;
        if (loopWindowTimer.seconds() >= 1.0) {
            loopLine = String.format("%.0f avg / %.0f max",
                    loopWindowSumMs / loopWindowCount, loopWindowMaxMs);
            loopWindowSumMs = 0.0;
            loopWindowMaxMs = 0.0;
            loopWindowCount = 0;
            loopWindowTimer.reset();
        }
    }

    private String errorLine() {
        String line = hardwareHealth.getErrorLine();
        return line.isEmpty() ? " " : line;
    }

    private static double squareStick(double value) {
        if (!TunableValues.DRIVE_STICK_SQUARED) {
            return value;
        }
        return value * Math.abs(value);
    }
}
