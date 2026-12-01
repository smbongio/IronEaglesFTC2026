package org.firstinspires.ftc.teamcode.interfaces;

/**
 * Interface for controlling the Shooter mechanism.
 */
public interface ShooterInterface extends MechanismInterface {
    /**
     * Runs the shooter at {@link org.firstinspires.ftc.teamcode.config.TunableValues#SHOOTER_POWER}
     * (+1 forward, -1 reverse). Open-loop; no ramp.
     */
    void runShooter(double speed);

    /** Applies leader/follower power; call once per loop. */
    void update();

    /** Power applied to the shooter motor (and copied to the follower) this loop. */
    double getAppliedPower();

    /** Commanded open-loop power (signed). */
    double getCommandedPower();

    /** Unused in open-loop mode (always 0). Kept for callers that log set/now. */
    double getTargetTps();

    /** Ticks/second from the shooter leader encoder (telemetry only). */
    double getMeasuredTps();

    /** True after open-loop power has been applied for the settle time. */
    boolean isAtSpeed();
}
