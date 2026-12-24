package org.firstinspires.ftc.teamcode;
//Make sure this matches your file location

import com.pedropathing.math.Pose;

public class OpModeStorage {
    public static Pose autonomousEndPose = new Pose(0, 0, 0);
    // default pose to avoid null errors

    /** Turret encoder count at "pointing forward", set by Turret.zeroHere(). Null = not zeroed
     *  yet this power cycle. Motor encoders keep counting between OpModes, so TeleOp can reuse
     *  the zero autonomous set. Statics reset when the robot app restarts. */
    public static Integer turretZeroTicks = null;
}