package org.firstinspires.ftc.teamcode;
//Make sure this matches your file location

import com.pedropathing.math.Pose;

/** Values handed from one OpMode to the next (e.g. autonomous -> TeleOp). Reset when the robot app restarts. */
public class OpModeStorage {
    public enum Alliance { BLUE, RED }

    /** Where autonomous ended. TeleOp only uses it if poseFromAuto is true. */
    public static Pose autonomousEndPose = new Pose(0, 0, 0);
    /** Set true by autonomous when it saves autonomousEndPose; TeleOp clears it after using it. */
    public static boolean poseFromAuto = false;
    /** Alliance chosen in autonomous; TeleOp starts with this selected. */
    public static Alliance alliance = Alliance.BLUE;
    /** Basket being aimed at when autonomous ended. */
    public static Field.Basket basket = Field.Basket.A;

    /** Turret encoder count at "pointing forward", set by Turret.zeroHere(). Null = not zeroed
     *  yet this power cycle. Motor encoders keep counting between OpModes, so TeleOp can reuse
     *  the zero autonomous set. */
    public static Integer turretZeroTicks = null;
}
