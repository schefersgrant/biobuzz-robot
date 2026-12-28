package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.OpModeStorage.Alliance;

/**
 * BIOBUZZ field positions, shared by autonomous and TeleOp.
 *
 * Pedro field coordinates: inches, (0, 0) in a corner, heading counter-clockwise from +X.
 * Everything is written for the BLUE alliance; RED is the mirror image across MIRROR_AXIS_X.
 * TODO: values marked TODO are guesses from the path planner drawing; measure them on a field.
 */
public final class Field {
    private Field() {}

    /** Red mirrors blue across the vertical line x = MIRROR_AXIS_X (field width / 2). */
    public static double MIRROR_AXIS_X = 141.5 / 2; // TODO: confirm field width (141.5 from your drawing)

    // ---------------- Goals (see-saw: the basket you score in moves when the goal tips) -------
    public static double BLUE_GOAL_X = 3.0;  // TODO
    /** The two possible basket heights along the wall (only Y changes when the goal tips). */
    public static double BASKET_A_Y = 80.0;  // TODO: basket nearer the middle of the field
    public static double BASKET_B_Y = 130.0; // TODO: basket nearer the far wall

    public enum Basket {
        A, B;

        public Basket other() {
            return this == A ? B : A;
        }
    }

    // ---------------- Robot poses (BLUE; heading in degrees) ----------------
    public static double[] BLUE_START = {58, 8, 90};        // matches the autonomous path
    /** Push the robot here (e.g. into a corner) and press gamepad 2 B in TeleOp to reset position. */
    public static double[] BLUE_RESET_POSE = {9, 9, 90};    // TODO
    /** Field direction (degrees) that "stick up" drives toward, seen from the BLUE driver station. */
    public static double BLUE_DRIVER_FORWARD_DEG = 90;      // TODO

    // ============================== Helpers ==============================

    /** Builds poses in degrees, mirrored for RED. */
    public static PoseFactory poses(Alliance alliance) {
        PoseFactory degrees = PoseFactory.degrees();
        return alliance == Alliance.RED ? degrees.mirrorX(MIRROR_AXIS_X) : degrees;
    }

    public static Pose goal(Alliance alliance, Basket basket) {
        double y = basket == Basket.A ? BASKET_A_Y : BASKET_B_Y;
        return poses(alliance).of(BLUE_GOAL_X, y, 0);
    }

    public static Pose start(Alliance alliance) {
        return poses(alliance).of(BLUE_START[0], BLUE_START[1], BLUE_START[2]);
    }

    public static Pose resetPose(Alliance alliance) {
        return poses(alliance).of(BLUE_RESET_POSE[0], BLUE_RESET_POSE[1], BLUE_RESET_POSE[2]);
    }

    /** Radians. Mirrored like a heading: red forward = 180 deg - blue forward. */
    public static double driverForward(Alliance alliance) {
        return poses(alliance).of(0, 0, BLUE_DRIVER_FORWARD_DEG).heading();
    }
}
