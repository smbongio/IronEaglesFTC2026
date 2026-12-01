package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.config.TunableValues;
import org.firstinspires.ftc.teamcode.interfaces.ShooterInterface;

/**
 * Two-motor shooter, open-loop percent power (no velocity PID / no ramp).
 * Every {@link #update()} the follower on ehPort3 gets the leader's applied power
 * (times {@link TunableValues#SHOOTER_FOLLOW_DIR}).
 *
 * ehPort3's encoder is the rear odometry pod: never reset it or change its direction.
 */
public class ShooterSubsystem implements ShooterInterface {

    private final DcMotorEx leader;
    private final DcMotor follower;
    private final ElapsedTime logTimer = new ElapsedTime();
    private final ElapsedTime runTimer = new ElapsedTime();
    private String lastCommand = "init";
    /** +1 / -1 while running; 0 when stopped. */
    private double commandedSign = 0.0;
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

    /** {@code speed} is +1 forward or -1 reverse at {@link TunableValues#SHOOTER_POWER}. */
    @Override
    public void runShooter(double speed) {
        lastCommand = "run";
        double sign = Math.signum(speed);
        if (sign == 0.0 && speed != 0.0) {
            sign = speed > 0.0 ? 1.0 : -1.0;
        }
        if (commandedSign == 0.0 && sign != 0.0) {
            runTimer.reset();
        }
        commandedSign = sign;
    }

    /** Same as {@link #runShooter} using the sign of {@code power}. */
    @Override
    public void setPower(double power) {
        runShooter(power);
    }

    @Override
    public void stop() {
        lastCommand = "stop";
        commandedSign = 0.0;
    }

    @Override
    public void update() {
        if (leader == null) {
            return;
        }
        double power = 0.0;
        if (commandedSign != 0.0) {
            // Open-loop: full commanded power immediately, no ramp / no velocity loop.
            power = commandedSign * Range.clip(TunableValues.SHOOTER_POWER, 0.0, 1.0);
        }
        leader.setPower(power * TunableValues.SHOOTER_DIR);
        if (follower != null) {
            follower.setPower(leader.getPower() * TunableValues.SHOOTER_FOLLOW_DIR);
        }
        logDiagnostics();
    }

    @Override
    public boolean isRunning() {
        return leader != null && commandedSign != 0.0;
    }

    /**
     * Open-loop has no ticks/s target; "at speed" means power has been applied long enough
     * for the flywheel to settle ({@link TunableValues#SHOOTER_SPINUP_SETTLE_S}).
     */
    @Override
    public boolean isAtSpeed() {
        return isRunning() && runTimer.seconds() >= TunableValues.SHOOTER_SPINUP_SETTLE_S;
    }

    @Override
    public double getAppliedPower() {
        return leader == null ? 0.0 : leader.getPower();
    }

    @Override
    public double getCommandedPower() {
        return commandedSign * TunableValues.SHOOTER_POWER;
    }

    @Override
    public double getTargetTps() {
        return 0.0;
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
        return String.format("%s power=%.0f%% now=%.0f ticks/s%s",
                lastCommand, Math.abs(getCommandedPower()) * 100.0, getMeasuredTps(),
                isAtSpeed() ? " READY" : "");
    }

    private void logDiagnostics() {
        if (commandedSign == 0.0) {
            wasLogging = false;
            return;
        }
        if (wasLogging && logTimer.seconds() < TunableValues.SHOOTER_LOG_PERIOD_S) {
            return;
        }
        RobotLog.i("[FLYWHEEL] power=%.0f%% now=%.0f ticks/s%s",
                Math.abs(getAppliedPower()) * 100.0, getMeasuredTps(),
                isAtSpeed() ? " READY" : "");
        logTimer.reset();
        wasLogging = true;
    }
}
