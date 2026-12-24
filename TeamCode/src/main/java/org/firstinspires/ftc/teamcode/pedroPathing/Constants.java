package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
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
 *  4. Foresight Tuner -> foresightConfig   (done; needed for any path following)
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
    // Foresight (path following). Tuned 2026-12-24 on a 6x6 ft tile area with turret+launcher
    // mounted. Re-run the Foresight Tuner on a full field if paths overshoot or stop short.
    // ---------------------------------------------------------------------------------------
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.24959855735959127);
                Controller secondaryTranslationalForward = Controller.proportional(0.09221999754808428);
                Controller primaryTranslationalLateral = Controller.proportional(0.3424925929843116);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1265418615370717);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011437014968755113));
                c.brake.set(Controller.proportionalFeedforward(0.009721462723441847));

                c.headingFeedback.set(Controller.proportional(1.3667756756630112));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06489470442046502, 0.004341856173542139));

                c.linearBrakeCoefficients.set(Matrix.diag(0.11662595213368407, 0.07919416778492772));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014139426270040423, 0.0013373032304196415));

                c.maxAchievableForwardVelocity.set(80.88535900622679);
                c.maxAchievableStrafeVelocity.set(67.70405584618763);
                c.naturalForwardDeceleration.set(30.51391334901782);
                c.naturalStrafeDeceleration.set(61.09727044107312);
            }
    );

    public static Mecanum drivetrain(HardwareMap h) {
        return new Mecanum(h, drivetrainConfig);
    }

    public static PinpointLocalizer localizer(HardwareMap h) {
        return new PinpointLocalizer(h, localizerConfig);
    }

    /** Full Pedro follower: paths, holding position, field-centric manual drive. */
    public static Follower create(HardwareMap h) {
        return new Follower(localizer(h), drivetrain(h), new Foresight(foresightConfig));
    }
}
