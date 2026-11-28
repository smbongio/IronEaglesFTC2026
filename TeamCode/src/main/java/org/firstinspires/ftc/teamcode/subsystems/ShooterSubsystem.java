package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.config.TunableValues;
import org.firstinspires.ftc.teamcode.interfaces.ShooterInterface;

/**
 * Two-motor shooter, open-loop power. ehPort2 is the leader; every {@link #update()} the
 * follower on ehPort3 gets the leader's power (times {@link TunableValues#SHOOTER_FOLLOW_DIR}).
 *
 * ehPort3's encoder is the rear odometry pod: never reset it or change its direction.
 * Leader encoder is kept only so we can log measured ticks/s for tuning.
 */
public class ShooterSubsystem implements ShooterInterface {

    private final DcMotorEx leader;
    private final DcMotor follower;
    private final ElapsedTime logTimer = new ElapsedTime();
    private String lastCommand = "init";
    /** Signed fraction of {@link TunableValues#SHOOTER_POWER} while running; 0 when stopped. */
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

    /** {@code speed} is +1 forward or -1 reverse at the current {@link TunableValues#SHOOTER_POWER}. */
    @Override
    public void runShooter(double speed) {
        lastCommand = "run";
        commandedSign = Math.signum(speed);
        if (commandedSign == 0.0 && speed != 0.0) {
            commandedSign = speed > 0.0 ? 1.0 : -1.0;
        }
    }

    /** Open-loop: same as {@link #runShooter} using the sign of {@code power}. */
    @Override
    public void setPower(double power) {
        runShooter(power);
    }

    /** Zero power on both motors; FLOAT lets the flywheel coast down. */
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
            power = Range.clip(commandedSign * TunableValues.SHOOTER_POWER, -1.0, 1.0);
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

    @Override
    public double getAppliedPower() {
        return leader == null ? 0.0 : leader.getPower();
    }

    @Override
    public double getCommandedPower() {
        return commandedSign * TunableValues.SHOOTER_POWER;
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
        return String.format("%s power=%.0f%% measured=%.0f ticks/s",
                lastCommand, getCommandedPower() * 100.0, getMeasuredTps());
    }

    private void logDiagnostics() {
        if (commandedSign == 0.0) {
            wasLogging = false;
            return;
        }
        if (wasLogging && logTimer.seconds() < TunableValues.SHOOTER_LOG_PERIOD_S) {
            return;
        }
        RobotLog.i("[FLYWHEEL] power=%.0f%% now=%.0f ticks/s",
                getCommandedPower() * 100.0, getMeasuredTps());
        logTimer.reset();
        wasLogging = true;
    }
}
