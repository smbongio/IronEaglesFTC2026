package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.config.TunableValues;
import org.firstinspires.ftc.teamcode.interfaces.ShooterInterface;

/**
 * Two-motor shooter. ehPort2 is the leader: a software velocity loop holds
 * {@link TunableValues#SHOOTER_TARGET_TPS} from its own encoder. Every {@link #update()}
 * the follower on ehPort3 gets the leader's applied power
 * (times {@link TunableValues#SHOOTER_FOLLOW_DIR}).
 *
 * The loop runs here (RUN_WITHOUT_ENCODER + setPower), not hub RUN_USING_ENCODER, because
 * in hub velocity mode {@code getPower()} reports the target fraction, not the power
 * actually applied — so the follower could not match.
 *
 * ehPort3's encoder is the rear odometry pod: never reset it or change its direction.
 */
public class ShooterSubsystem implements ShooterInterface {

    private final DcMotorEx leader;
    private final DcMotor follower;
    private final ElapsedTime logTimer = new ElapsedTime();
    private String lastCommand = "init";
    /** Signed ticks/s target while running; 0 when stopped. */
    private double commandedTps = 0.0;
    private double lastLoopPower = 0.0;
    private boolean wasLogging;

    public ShooterSubsystem(DcMotor leaderMotor, DcMotor followerMotor) {
        if (leaderMotor instanceof DcMotorEx) {
            leader = (DcMotorEx) leaderMotor;
            leader.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            leader.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        } else {
            leader = null;
            if (leaderMotor != null) {
                RobotLog.e("[SHOOTER] ehPort2 cannot read velocity; shooter disabled.");
            }
        }
        follower = followerMotor;
        if (follower == null) {
            RobotLog.w("[SHOOTER] Follower ehPort3 missing; shooting with ehPort2 only.");
        }
    }

    /** {@code speed} is +1 forward or -1 reverse at {@link TunableValues#SHOOTER_TARGET_TPS}. */
    @Override
    public void runShooter(double speed) {
        lastCommand = "run";
        double sign = Math.signum(speed);
        if (sign == 0.0 && speed != 0.0) {
            sign = speed > 0.0 ? 1.0 : -1.0;
        }
        commandedTps = sign * TunableValues.SHOOTER_TARGET_TPS;
    }

    /** Same as {@link #runShooter} using the sign of {@code power}. */
    @Override
    public void setPower(double power) {
        runShooter(power);
    }

    @Override
    public void stop() {
        lastCommand = "stop";
        commandedTps = 0.0;
        lastLoopPower = 0.0;
    }

    @Override
    public void update() {
        if (leader == null) {
            return;
        }
        double power = 0.0;
        if (commandedTps != 0.0) {
            double error = commandedTps - getMeasuredTps();
            power = Range.clip(
                    TunableValues.SHOOTER_KF * commandedTps + TunableValues.SHOOTER_KP * error,
                    -1.0, 1.0);
        }
        lastLoopPower = power;
        leader.setPower(power * TunableValues.SHOOTER_DIR);
        if (follower != null) {
            // Copy the power the hub actually applied to the leader.
            follower.setPower(leader.getPower() * TunableValues.SHOOTER_FOLLOW_DIR);
        }
        logDiagnostics();
    }

    @Override
    public boolean isRunning() {
        return leader != null && commandedTps != 0.0;
    }

    /**
     * True when measured ticks/s is within {@link TunableValues#SHOOTER_AT_SPEED_FRAC}
     * of the commanded target.
     */
    @Override
    public boolean isAtSpeed() {
        if (!isRunning()) {
            return false;
        }
        double target = Math.abs(commandedTps);
        return target > 0.0
                && Math.abs(getMeasuredTps()) >= target * TunableValues.SHOOTER_AT_SPEED_FRAC;
    }

    @Override
    public double getAppliedPower() {
        return leader == null ? 0.0 : leader.getPower();
    }

    @Override
    public double getCommandedPower() {
        return lastLoopPower;
    }

    @Override
    public double getTargetTps() {
        return commandedTps;
    }

    @Override
    public double getMeasuredTps() {
        return leader == null ? 0.0 : leader.getVelocity() * TunableValues.SHOOTER_DIR;
    }

    @Override
    public String getCommandStatus() {
        if (leader == null) {
            return lastCommand + " motor=NULL";
        }
        return String.format("%s set=%.0f now=%.0f ticks/s power=%.0f%%%s",
                lastCommand, commandedTps, getMeasuredTps(),
                Math.abs(getAppliedPower()) * 100.0,
                isAtSpeed() ? " READY" : "");
    }

    private void logDiagnostics() {
        if (commandedTps == 0.0) {
            wasLogging = false;
            return;
        }
        if (wasLogging && logTimer.seconds() < TunableValues.SHOOTER_LOG_PERIOD_S) {
            return;
        }
        RobotLog.i("[FLYWHEEL] set=%.0f now=%.0f ticks/s power=%.0f%%%s",
                commandedTps, getMeasuredTps(), Math.abs(getAppliedPower()) * 100.0,
                isAtSpeed() ? " READY" : "");
        logTimer.reset();
        wasLogging = true;
    }
}
