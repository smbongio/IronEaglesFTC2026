package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.TunableValues;

import java.util.ArrayList;
import java.util.List;

/**
 * Field pose from mecanum drive-motor encoders + Control Hub IMU yaw.
 * Dead-wheel pods are not used.
 *
 * Field frame: +X audience, +Y blue, heading 0 faces +X, counter-clockwise positive.
 * Robot forward/strafe come from the four drive encoders (same DIR signs as motor power).
 * Heading comes only from the IMU.
 */
public class MecanumImuOdometry {
    private static final double LOG_PERIOD_SEC = 0.10;
    private static final int MAX_TICK_STEP = 8000;

    private final DcMotor fl;
    private final DcMotor fr;
    private final DcMotor bl;
    private final DcMotor br;
    private final IMU imu;
    private final ElapsedTime logTimer = new ElapsedTime();
    private final ElapsedTime velocityTimer = new ElapsedTime();

    private int flTicks;
    private int frTicks;
    private int blTicks;
    private int brTicks;
    private int lastFl;
    private int lastFr;
    private int lastBl;
    private int lastBr;

    private String flError;
    private String frError;
    private String blError;
    private String brError;
    private String imuError;

    /** Field heading = imuYawDeg + headingOffsetDeg (wrapped). */
    private double headingOffsetDeg;
    private double startHeadingDeg;

    private double xMm;
    private double yMm;
    private double headingRad;
    private double totalTurnRad;
    private double velXMmS;
    private double velYMmS;
    private double velHeadingRadS;
    private boolean poseValid;

    private boolean wasActive;
    private double lastLoggedXMm;
    private double lastLoggedYMm;
    private double lastLoggedHeadingRad;

    public MecanumImuOdometry(HardwareMap hardwareMap,
                              DcMotor frontLeft, DcMotor frontRight,
                              DcMotor backLeft, DcMotor backRight,
                              double startXIn, double startYIn, double startHeadingDeg) {
        fl = frontLeft;
        fr = frontRight;
        bl = backLeft;
        br = backRight;
        if (fl == null) {
            flError = "frontLeft missing";
        }
        if (fr == null) {
            frError = "frontRight missing";
        }
        if (bl == null) {
            blError = "backLeft missing";
        }
        if (br == null) {
            brError = "backRight missing";
        }

        IMU built = null;
        try {
            built = hardwareMap.get(IMU.class, "imu");
            RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                    TunableValues.IMU_LOGO_DIRECTION, TunableValues.IMU_USB_DIRECTION);
            built.initialize(new IMU.Parameters(orientation));
            built.resetYaw();
            imuError = null;
        } catch (Exception e) {
            RobotLog.e("[ODO] IMU init failed: %s", e.getMessage());
            imuError = "imu missing/failed";
            built = null;
        }
        imu = built;

        this.startHeadingDeg = startHeadingDeg;
        headingOffsetDeg = startHeadingDeg;
        xMm = startXIn * 25.4;
        yMm = startYIn * 25.4;
        headingRad = Math.toRadians(startHeadingDeg);
        readEncoders();
        snapshotEncoders();
        zeroVelocity();
        velocityTimer.reset();
        poseValid = isPresent();

        RobotLog.i("[ODO] mecanum+IMU init FIELD X=%.1f Y=%.1f in heading=%.1f  ticks/in=%.1f strafeTicks/in=%.1f  logo=%s usb=%s  fl=%s fr=%s bl=%s br=%s imu=%s",
                startXIn, startYIn, startHeadingDeg,
                TunableValues.DRIVE_TICKS_PER_INCH, TunableValues.DRIVE_STRAFE_TICKS_PER_INCH,
                TunableValues.IMU_LOGO_DIRECTION, TunableValues.IMU_USB_DIRECTION,
                fl != null ? "ok" : "MISSING",
                fr != null ? "ok" : "MISSING",
                bl != null ? "ok" : "MISSING",
                br != null ? "ok" : "MISSING",
                imu != null ? "ok" : "MISSING");
    }

    public void update() {
        readEncoders();
        if (!isPresent()) {
            poseValid = false;
            return;
        }

        int dFl = flTicks - lastFl;
        int dFr = frTicks - lastFr;
        int dBl = blTicks - lastBl;
        int dBr = brTicks - lastBr;
        snapshotEncoders();

        if (Math.abs(dFl) > MAX_TICK_STEP || Math.abs(dFr) > MAX_TICK_STEP
                || Math.abs(dBl) > MAX_TICK_STEP || Math.abs(dBr) > MAX_TICK_STEP) {
            RobotLog.w("[ODO] skipped encoder step FL=%d FR=%d BL=%d BR=%d", dFl, dFr, dBl, dBr);
            zeroVelocity();
            syncHeadingFromImu();
            return;
        }

        // Same DIR as motor power so +forward command → positive corrected ticks.
        double cFl = dFl * TunableValues.FRONT_LEFT_DIR;
        double cFr = dFr * TunableValues.FRONT_RIGHT_DIR;
        double cBl = dBl * TunableValues.BACK_LEFT_DIR;
        double cBr = dBr * TunableValues.BACK_RIGHT_DIR;

        double forwardIn = (cFl + cFr + cBl + cBr) / 4.0 / TunableValues.DRIVE_TICKS_PER_INCH;
        // Matches this robot's mecanum mix (see DIR-corrected wheel signs for +x strafe).
        double strafeRightIn = (cFl - cFr - cBl + cBr) / 4.0 / TunableValues.DRIVE_STRAFE_TICKS_PER_INCH;

        double prevHeading = headingRad;
        syncHeadingFromImu();
        // Midpoint heading for the step (reduces arc error while turning and translating).
        double h = wrapRadians(prevHeading + wrapRadians(headingRad - prevHeading) / 2.0);
        double cos = Math.cos(h);
        double sin = Math.sin(h);
        // Facing +X: forward → +X; robot-right → −Y.
        double dxIn = forwardIn * cos - strafeRightIn * sin;
        double dyIn = forwardIn * sin - strafeRightIn * cos;

        double newX = xMm + dxIn * 25.4;
        double newY = yMm + dyIn * 25.4;
        double dHeading = wrapRadians(headingRad - prevHeading);
        totalTurnRad += dHeading;

        double dt = velocityTimer.seconds();
        velocityTimer.reset();
        if (dt > 0.001) {
            velXMmS = (newX - xMm) / dt;
            velYMmS = (newY - yMm) / dt;
            velHeadingRadS = dHeading / dt;
        }
        xMm = newX;
        yMm = newY;
        poseValid = true;
    }

    private void syncHeadingFromImu() {
        try {
            double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            headingRad = Math.toRadians(wrapDegrees(yaw + headingOffsetDeg));
            imuError = null;
        } catch (RuntimeException e) {
            imuError = "imu disconnected";
        }
    }

    public List<String> getCurrentHardwareErrors() {
        List<String> errors = new ArrayList<>();
        if (flError != null) {
            errors.add(flError);
        }
        if (frError != null) {
            errors.add(frError);
        }
        if (blError != null) {
            errors.add(blError);
        }
        if (brError != null) {
            errors.add(brError);
        }
        if (imuError != null) {
            errors.add(imuError);
        }
        return errors;
    }

    public boolean isPresent() {
        return fl != null && fr != null && bl != null && br != null && imu != null;
    }

    public void setPoseInches(double xIn, double yIn, double headingDeg) {
        startHeadingDeg = headingDeg;
        readEncoders();
        snapshotEncoders();
        xMm = xIn * 25.4;
        yMm = yIn * 25.4;
        if (imu != null) {
            try {
                double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
                headingOffsetDeg = wrapDegrees(headingDeg - yaw);
                headingRad = Math.toRadians(headingDeg);
                imuError = null;
            } catch (RuntimeException e) {
                imuError = "imu disconnected";
                headingRad = Math.toRadians(headingDeg);
            }
        } else {
            headingRad = Math.toRadians(headingDeg);
        }
        zeroVelocity();
        velocityTimer.reset();
        poseValid = isPresent();
        RobotLog.i("[ODO] Pose set to FIELD X=%.1f Y=%.1f in heading=%.1f", xIn, yIn, headingDeg);
    }

    public void setPositionInches(double xIn, double yIn) {
        if (!isPresent()) {
            return;
        }
        xMm = xIn * 25.4;
        yMm = yIn * 25.4;
    }

    /** Keeps field X/Y and restores the start/park heading (Back button). */
    public void resetHeading() {
        if (!isPresent()) {
            return;
        }
        try {
            double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            headingOffsetDeg = wrapDegrees(startHeadingDeg - yaw);
            headingRad = Math.toRadians(startHeadingDeg);
            RobotLog.i("[ODO] Heading restored to start %.1f deg (Back button).", startHeadingDeg);
        } catch (RuntimeException e) {
            imuError = "imu disconnected";
        }
    }

    public double getHeadingDegrees() {
        return Math.toDegrees(headingRad);
    }

    public double getTotalTurnDegrees() {
        return Math.toDegrees(totalTurnRad);
    }

    public double getDriveHeadingDegrees(double stickZeroDeg) {
        return wrapDegrees(getHeadingDegrees() - stickZeroDeg);
    }

    public double getPosXMm() {
        return xMm;
    }

    public double getPosYMm() {
        return yMm;
    }

    /** Drive-motor ticks (FL/FR/BL/BR), for telemetry compatibility. */
    public int getLeftTicks() {
        return flTicks;
    }

    public int getRightTicks() {
        return frTicks;
    }

    public int getRearTicks() {
        return blTicks;
    }

    public int getBrTicks() {
        return brTicks;
    }

    public boolean hasLocalizerVelocity() {
        return poseValid;
    }

    public double getVelXMmS() {
        return velXMmS;
    }

    public double getVelYMmS() {
        return velYMmS;
    }

    public double getVelHeadingRadS() {
        return velHeadingRadS;
    }

    public void logOdometryDiagnostics() {
        if (!isPresent()) {
            return;
        }
        boolean active = Math.abs(xMm - lastLoggedXMm) > 0.5
                || Math.abs(yMm - lastLoggedYMm) > 0.5
                || Math.abs(wrapRadians(headingRad - lastLoggedHeadingRad)) > Math.toRadians(0.1);
        if (!active && !wasActive) {
            return;
        }
        if (active == wasActive && logTimer.seconds() < LOG_PERIOD_SEC) {
            return;
        }
        RobotLog.i("[ODO] WHEELS FL=%d FR=%d BL=%d BR=%d  FIELD X=%.1f Y=%.1f in heading=%.1f totalTurn=%.1f  vX=%.0f vY=%.0f mm/s  w=%.2f rad/s",
                flTicks, frTicks, blTicks, brTicks, xMm / 25.4, yMm / 25.4, getHeadingDegrees(),
                getTotalTurnDegrees(), velXMmS, velYMmS, velHeadingRadS);
        logTimer.reset();
        wasActive = active;
        lastLoggedXMm = xMm;
        lastLoggedYMm = yMm;
        lastLoggedHeadingRad = headingRad;
    }

    private void readEncoders() {
        flTicks = readFl();
        frTicks = readFr();
        blTicks = readBl();
        brTicks = readBr();
    }

    private int readFl() {
        if (fl == null) {
            return 0;
        }
        try {
            flError = null;
            return fl.getCurrentPosition();
        } catch (RuntimeException e) {
            flError = "frontLeft disconnected";
            return flTicks;
        }
    }

    private int readFr() {
        if (fr == null) {
            return 0;
        }
        try {
            frError = null;
            return fr.getCurrentPosition();
        } catch (RuntimeException e) {
            frError = "frontRight disconnected";
            return frTicks;
        }
    }

    private int readBl() {
        if (bl == null) {
            return 0;
        }
        try {
            blError = null;
            return bl.getCurrentPosition();
        } catch (RuntimeException e) {
            blError = "backLeft disconnected";
            return blTicks;
        }
    }

    private int readBr() {
        if (br == null) {
            return 0;
        }
        try {
            brError = null;
            return br.getCurrentPosition();
        } catch (RuntimeException e) {
            brError = "backRight disconnected";
            return brTicks;
        }
    }

    private void snapshotEncoders() {
        lastFl = flTicks;
        lastFr = frTicks;
        lastBl = blTicks;
        lastBr = brTicks;
    }

    private void zeroVelocity() {
        velXMmS = 0.0;
        velYMmS = 0.0;
        velHeadingRadS = 0.0;
    }

    private static double wrapRadians(double heading) {
        while (heading > Math.PI) {
            heading -= 2.0 * Math.PI;
        }
        while (heading <= -Math.PI) {
            heading += 2.0 * Math.PI;
        }
        return heading;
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
