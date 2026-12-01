package org.firstinspires.ftc.teamcode.interfaces;

/**
 * Interface for controlling the Shooter mechanism.
 */
public interface ShooterInterface extends MechanismInterface {
    /**
     * Runs the shooter at {@link org.firstinspires.ftc.teamcode.config.TunableValues#SHOOTER_TARGET_TPS}
     * (+1 forward, -1 reverse). Leader holds ticks/s; follower copies leader power.
     */
    void runShooter(double speed);

    /** Applies leader velocity loop + follower power copy; call once per loop. */
    void update();

    /** Power applied to the shooter leader (and copied to the follower) this loop. */
    double getAppliedPower();

    /** Last velocity-loop power command (signed fraction), before SHOOTER_DIR. */
    double getCommandedPower();

    /** Commanded ticks/second (signed). */
    double getTargetTps();

    /** Measured ticks/second from the shooter leader encoder. */
    double getMeasuredTps();

    /** True when measured ticks/s is close enough to the target. */
    boolean isAtSpeed();
}
