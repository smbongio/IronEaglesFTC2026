package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.config.TunableValues;

/**
 * Drawbridge on Control Hub servo port 4 ({@code chServo4}).
 * Position 1 = up, 0 = down. Starts up.
 */
public class DrawbridgeSubsystem {

    private final Servo servo;
    private double commanded = TunableValues.DRAWBRIDGE_UP_POS;

    public DrawbridgeSubsystem(Servo servo) {
        this.servo = servo;
        if (servo == null) {
            RobotLog.e("[DRAWBRIDGE] Servo is NULL! Check hardware config name 'chServo4'.");
            return;
        }
        goUp();
    }

    public void goUp() {
        setPosition(TunableValues.DRAWBRIDGE_UP_POS);
    }

    public void goDown() {
        setPosition(TunableValues.DRAWBRIDGE_DOWN_POS);
    }

    public void setPosition(double position) {
        commanded = Math.max(0.0, Math.min(1.0, position));
        if (servo != null) {
            servo.setPosition(commanded);
        }
    }

    public double getCommandedPosition() {
        return commanded;
    }

    public boolean isPresent() {
        return servo != null;
    }
}
