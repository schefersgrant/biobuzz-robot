package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.OpModeStorage.Alliance;

/**
 * BIOBUZZ field positions, shared by autonomous and TeleOp.
 * The HIVEs are in the centre of the field; red and blue are mirror images left/right.
 *
 * Pedro field coordinates: inches, (0, 0) in a corner, heading counter-clockwise from +X.
 * Robot poses are written for the BLUE alliance; RED is the mirror image across MIRROR_AXIS_X.
 * HIVE CELL positions are given for each alliance separately (measured).
 */
public final class Field {
    private Field() {}

    /** Red mirrors blue across the vertical line x = MIRROR_AXIS_X (field width / 2). */
    public static double MIRROR_AXIS_X = 144.0 / 2; //might be 141.5?

    // ---------------- HIVE CELLs ----------------
    // Each alliance shoots into the upward-facing CELL of its own HIVE. When the HIVE TIPS, the
    // other CELL faces up, so the target moves in Y. Basket A / B = which CELL is up.
    // Positions are the CELL's front lip, measured in the Pedro visualizer.
    public static double BLUE_CELL_X = 84.0;  // centre of the CELL's 20 in length
    public static double RED_CELL_X = 58.0;   // measured (not mirrored: 2*72-84 would be 60)
    public static double CELL_A_LIP_Y = 50.0; // CELL up on the red-garden side
    public static double CELL_B_LIP_Y = 90.0; // CELL up on the other side

    /** CELL opening: ~20 in long along X, ~12 in deep along Y (competition manual 9.6). */
    public static double CELL_LENGTH = 20.0;
    /** How far past the front lip, toward the HIVE centre, to aim. 6 = middle of the 12 in depth.
     *  Make it negative if the "front lip" turns out to be the inner edge. */
    public static double AIM_DEPTH = 6.0;

    // ---------------- Bank shots ----------------
    // From in front of a CELL, aim at its middle. From a corner, aim toward the FAR end of the
    // CELL so the ball banks off the far end wall and drops in.
    /** 0 = always aim at the middle. 1 = slide all the way to the far end on a shot along X. */
    public static double BANK_GAIN = 0.8;
    /** The farthest aim point stays this far in from the far end wall. */
    public static double BANK_END_INSET = 3.0;

    public enum Basket {
        A, B;

        public Basket other() {
            return this == A ? B : A;
        }
    }

    // ---------------- Robot poses (BLUE; heading in degrees) ----------------
    public static double[] BLUE_START = {58, 8, 0};        // matches the autonomous path
    /** Push the robot here (e.g. into a corner) and press gamepad 2 B in TeleOp to reset position. */
    public static double[] BLUE_RESET_POSE = {137, 134, 270}; // blue garden corner, facing the blue parking zone
    /** Field direction (degrees) that "stick up" drives toward, seen from the BLUE driver station. */
    public static double BLUE_DRIVER_FORWARD_DEG = 180;      // i think this is right???

    // ============================== Helpers ==============================

    /** Builds poses in degrees, mirrored for RED. */
    public static PoseFactory poses(Alliance alliance) {
        PoseFactory degrees = PoseFactory.degrees();
        return alliance == Alliance.RED ? degrees.mirrorX(MIRROR_AXIS_X) : degrees;
    }

    /** Middle of the CELL opening (no bank adjustment). */
    public static Pose cellCenter(Alliance alliance, Basket basket) {
        double lip = basket == Basket.A ? CELL_A_LIP_Y : CELL_B_LIP_Y;
        double hiveCenterY = (CELL_A_LIP_Y + CELL_B_LIP_Y) / 2;
        double inward = Math.signum(hiveCenterY - lip);
        double x = alliance == Alliance.BLUE ? BLUE_CELL_X : RED_CELL_X;
        return new Pose(x, lip + inward * AIM_DEPTH, 0);
    }

    /**
     * Where the turret should aim from {@code robot}: the CELL's middle when shooting from in
     * front of it, sliding toward the FAR end of the CELL as the shot comes in more along the
     * CELL's length (corner shots), so the ball banks off the far end wall.
     */
    public static Pose aimPoint(Alliance alliance, Basket basket, Pose robot) {
        Pose c = cellCenter(alliance, basket);
        double dx = c.x() - robot.x(), dy = c.y() - robot.y();
        double dist = Math.hypot(dx, dy);
        // How much of the shot runs along the CELL's length: 0 = square on, +/-1 = end on.
        double along = dist > 1e-6 ? dx / dist : 0;
        double maxShift = CELL_LENGTH / 2 - BANK_END_INSET;
        // Shift in the direction of travel = toward the far end.
        return new Pose(c.x() + BANK_GAIN * along * maxShift, c.y(), 0);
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
