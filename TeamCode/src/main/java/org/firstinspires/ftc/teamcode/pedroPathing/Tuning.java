package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedroPathing.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedroPathing.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedroPathing.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedroPathing.procedures.Tests;

/**
 * Registers Pedro's AutoTune procedures. With the robot on and your laptop connected to the
 * Control Hub's Wi-Fi, open http://192.168.43.1:10158 and run them top to bottom.
 */
public class Tuning {

    @Tuner(name = "1. Mecanum Tuner")
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    @Tuner(name = "2. Pinpoint Tuner")
    public static Procedure pinpointTuner() {
        // Passing the drivetrain lets the tuner spin the robot to find the pod offsets itself.
        return new PinpointTuner(Constants::drivetrain);
    }

    @Tuner(name = "3. Tests")
    public static Procedure tests() {
        // Foresight is null until it is tuned, so only the Localization, Odometry, Pose and
        // Driving tests work for now. See Constants.java for what to change after tuning.
        return new Tests(Constants::drivetrain, Constants::localizer, null);
    }

    @Tuner(name = "4. Foresight Tuner")
    public static Procedure foresightTuner() {
        return new ForesightTuner(Constants::localizer, Constants::drivetrain);
    }
}
