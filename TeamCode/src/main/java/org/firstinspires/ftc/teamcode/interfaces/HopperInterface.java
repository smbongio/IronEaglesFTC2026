package org.firstinspires.ftc.teamcode.interfaces;

/**
 * Position-controlled hopper servo. Rest is home; feed moves about 180° away.
 */
public interface HopperInterface extends MechanismInterface {

    /**
     * +speed → feed, −speed → reverse feed, 0 → home. Magnitude is ignored.
     */
    void runHopper(double speed);

    void goHome();

    void goFeed();

    void goFeedReverse();

    /** Last commanded position: 0.5 home, 1.0 feed, 0.0 reverse. */
    double getCommandedPosition();
}
