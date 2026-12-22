package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Pedro Pathing 3 constants for the BIOBUZZ robot.
 *
 * Tuning is done in the AutoTune web page (http://192.168.43.1:10158 while connected to the
 * robot). Each tuner prints a code block at the end: paste it over the matching block below.
 *
 *  1. Mecanum Tuner  -> drivetrainConfig   (confirms motor directions)
 *  2. Pinpoint Tuner -> localizerConfig    (pod directions + offsets)
 *  3. Tests > Localization Test            (check x/y/heading go the right way)
 *  4. Foresight Tuner -> foresightConfig   (needed before any path following)
 */
public class Constants {

    // ---------------------------------------------------------------------------------------
    // Drivetrain. Motor names match the robot configuration on the Driver Station.
    // Directions are carried over from DECODE (left FORWARD, right REVERSE). Confirm with the
    // Mecanum Tuner: in Pedro, every wheel must spin FORWARD for a positive power.
    // ---------------------------------------------------------------------------------------
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("e1");
        c.backLeftName.set("e0");
        c.frontRightName.set("c1");
        c.backRightName.set("c0");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true); // BRAKE when the sticks are released in TeleOp
    });

    // ---------------------------------------------------------------------------------------
    // Pinpoint, on Control Hub I2C bus 0. Directions and offsets are PLACEHOLDERS: replace
    // this whole block with the Pinpoint Tuner's output.
    // ---------------------------------------------------------------------------------------
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(2.375419486387917);
        c.yPodOffset.set(-6.074304633888825);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // ---------------------------------------------------------------------------------------
    // Foresight (the path-following algorithm). NOT TUNED YET.
    // After running the Foresight Tuner:
    //   1. Paste its "public static ForesightConfig foresightConfig = ..." block here and add
    //      these imports: com.pedropathing.algorithm.Foresight,
    //      com.pedropathing.algorithm.ForesightConfig, com.pedropathing.controllers.Controller,
    //      com.pedropathing.math.Matrix, com.pedropathing.math.Vector2D
    //   2. Replace the body of create() with:
    //        return new Follower(localizer(h), drivetrain(h), new Foresight(foresightConfig));
    //   3. In Tuning.tests(), replace the null with () -> new Foresight(Constants.foresightConfig)
    // ---------------------------------------------------------------------------------------

    public static Mecanum drivetrain(HardwareMap h) {
        return new Mecanum(h, drivetrainConfig);
    }

    public static PinpointLocalizer localizer(HardwareMap h) {
        return new PinpointLocalizer(h, localizerConfig);
    }

    /** Full Pedro follower (paths, hold, field-centric manual). Needs Foresight tuned first. */
    public static Follower create(HardwareMap h) {
        throw new IllegalStateException(
                "Pedro Foresight is not tuned yet. Run the Foresight Tuner and follow the steps in "
                        + "Constants.java before using an OpMode that needs the Follower.");
    }
}
