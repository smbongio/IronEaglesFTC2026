package org.firstinspires.ftc.teamcode.interfaces;

/**
 * Interface defining operational capabilities for a Mecanum drivetrain.
 */
public interface DrivetrainInterface {
    /**
     * Drives the robot given translational and rotational velocity inputs.
     *
     * @param x  Strafe input (-1.0 to 1.0, right is positive)
     * @param y  Forward input (-1.0 to 1.0, forward is positive)
     * @param rx Rotation input (-1.0 to 1.0, clockwise is positive)
     */
    void drive(double x, double y, double rx);

    /**
     * Robot-centric drive after rotating stick inputs by odometry heading (degrees).
     * Heading 0 is robot-centric. Rotation (rx) is not field-rotated.
     */
    void driveFieldCentric(double x, double y, double rx, double headingDeg);

    /**
     * Halts all drivetrain motor outputs.
     */
    void stop();

    /**
     * Latest gamepad command after deadzone: y (forward), x (strafe), rx (rotate).
     */
    String getStickStatus();

    /**
     * Power last requested of FL, FR, BL, BR.
     */
    String getRequestedPowerStatus();

    /**
     * Encoder ticks/second measured on FL, FR, BL, BR.
     */
    String getTicksPerSecStatus();

    /**
     * Writes gamepad vs requested power vs encoder ticks/s to RobotLog when due.
     */
    void logWheelDiagnostics();

    /**
     * Current encoder positions FL, FR, BL, BR (0 if that motor is missing).
     * These are the drive motors' own encoders, not the dead-wheel pods.
     */
    int[] getWheelPositions();

    /** Mean |Δencoder| across present drive motors since {@code start}. */
    double meanAbsTickDelta(int[] start);

    /**
     * Mean absolute encoder travel since {@code start} in inches (forward or strafe).
     * Uses {@code ticksPerInch} so strafe can use a different scale than forward.
     */
    double meanAbsTravelInches(int[] start, double ticksPerInch);
}
