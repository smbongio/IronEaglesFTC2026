package org.firstinspires.ftc.teamcode.interfaces;

/**
 * Interface for controlling the Shooter mechanism.
 */
public interface ShooterInterface extends MechanismInterface {
    /**
     * Runs the shooter open-loop at {@link org.firstinspires.ftc.teamcode.config.TunableValues#SHOOTER_POWER}
     * (+1 forward, -1 reverse).
     */
    void runShooter(double speed);

    /** Applies motor power; call once per loop while the OpMode runs. */
    void update();

    /** Power applied to the shooter motor (and copied to the follower) this loop. */
    double getAppliedPower();

    /** Signed commanded power fraction (0 when stopped). */
    double getCommandedPower();

    /** Ticks/second the shooter's encoder is reading (diagnostic only). */
    double getMeasuredTps();
}
