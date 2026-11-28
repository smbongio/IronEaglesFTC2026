package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.config.TunableValues;
import org.firstinspires.ftc.teamcode.interfaces.HopperInterface;

/**
 * Hopper on a REV Smart Servo in angular (position) mode on Expansion Hub servo port 0.
 * Rest position is {@link TunableValues#HOPPER_HOME_POS} (0.5 = 180°). Holding the feed
 * button moves to a position 180° away; releasing returns home.
 * Program the servo out of continuous mode with the REV SRS Programmer.
 */
public class HopperSubsystem implements HopperInterface {

    private final Servo servo;
    private String lastCommand = "init";
    private double lastPosition = Double.NaN;

    public HopperSubsystem(Servo servo) {
        this.servo = servo;
        if (servo == null) {
            RobotLog.e("[HOPPER SUBSYSTEM ERROR] Hopper Servo is NULL! Check hardware config name 'ehServo0'.");
            return;
        }
        goHome();
    }

    /** +speed → feed position, −speed → reverse feed position. Magnitude is ignored. */
    @Override
    public void runHopper(double speed) {
        if (speed > 0.0) {
            goFeed();
        } else if (speed < 0.0) {
            goFeedReverse();
        } else {
            goHome();
        }
    }

    @Override
    public void setPower(double power) {
        runHopper(power);
    }

    /** Returns the hopper to the rest / starting position. */
    @Override
    public void stop() {
        goHome();
    }

    /** Rest / start: always 0.5. */
    public void goHome() {
        setPosition(0.5, "home");
    }

    /** Feed while held: always 1.0. */
    public void goFeed() {
        setPosition(1.0, "feed");
    }

    /** Reverse feed while held: always 0.0. */
    public void goFeedReverse() {
        setPosition(0.0, "feed-reverse");
    }

    /** Last position we commanded (0.5 home, 1.0 feed, 0.0 reverse). */
    public double getCommandedPosition() {
        return Double.isNaN(lastPosition) ? TunableValues.HOPPER_HOME_POS : lastPosition;
    }

    @Override
    public boolean isRunning() {
        return servo != null && !Double.isNaN(lastPosition)
                && Math.abs(lastPosition - TunableValues.HOPPER_HOME_POS) > 0.01;
    }

    @Override
    public String getCommandStatus() {
        if (servo == null) {
            return lastCommand + " servo=NULL";
        }
        return String.format("%s pos=%.2f", lastCommand, servo.getPosition());
    }

    private void setPosition(double position, String command) {
        lastCommand = command;
        lastPosition = position;
        if (servo != null) {
            servo.setPosition(position);
        }
    }
}
