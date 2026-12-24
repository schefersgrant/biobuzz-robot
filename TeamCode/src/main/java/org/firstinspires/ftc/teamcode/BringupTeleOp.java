package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.sub_systems.FlowerServo;
import org.firstinspires.ftc.teamcode.sub_systems.Intake;

/**
 * Bring-up TeleOp for the BIOBUZZ robot: drivetrain, intake, flower servo and odometry readout.
 *
 * This drives the Pedro Mecanum drivetrain and reads the Pinpoint directly instead of using a
 * Follower, so it works before Foresight is tuned.
 *
 * Gamepad 1
 *   Left stick        drive (forward/strafe)    Right stick X   turn
 *   Left bumper       hold for slow mode
 *   Back              toggle robot-centric / field-centric (field-centric needs good odometry)
 *   Start             reset pose to (0, 0, 0)
 *   Left trigger      intake (stages 1-2 only)  Right trigger   outtake (stages 1-2)
 *   A                 flower servo: collect     B               flower servo: stow
 */
@TeleOp(name = "Bringup TeleOp", group = "Robot")
public class BringupTeleOp extends OpMode {
    public static double SLOW_MODE_SCALE = 0.4;

    private Mecanum drivetrain;
    private PinpointLocalizer localizer;
    private Intake intake;
    private FlowerServo flower;

    private boolean fieldCentric = false;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drivetrain = Constants.drivetrain(hardwareMap);
        localizer = Constants.localizer(hardwareMap); // recalibrates the Pinpoint IMU: keep still
        intake = new Intake(hardwareMap);
        flower = new FlowerServo(hardwareMap);

        telemetry.addLine("Initialized. Keep the robot still until you press start.");
        if (!FlowerServo.positionsSet()) {
            telemetry.addLine("Flower servo positions not set: A/B do nothing yet.");
        }
    }

    @Override
    public void start() {
        localizer.setPose(OpModeStorage.autonomousEndPose);
        loopTimer.reset();
    }

    @Override
    public void loop() {
        localizer.update();
        Pose pose = localizer.pose();

        // ---------------- Drive ----------------
        // Pedro convention: +forward, +strafe = LEFT, +turn = counter-clockwise.
        double scale = gamepad1.left_bumper ? SLOW_MODE_SCALE : 1.0;
        double forward = -gamepad1.left_stick_y * scale;
        double strafe = -gamepad1.left_stick_x * scale;
        double turn = -gamepad1.right_stick_x * scale;

        if (gamepad1.backWasPressed()) fieldCentric = !fieldCentric;
        if (gamepad1.startWasPressed()) localizer.setPose(Pose.zero());

        DrivePowers powers = fieldCentric
                ? ManualDrive.fieldCentric(forward, strafe, turn, pose.heading())
                : new DrivePowers(forward, strafe, turn);
        drivetrain.drive(powers, true);

        // ---------------- Intake ----------------
        if (gamepad1.left_trigger > 0.1) {
            intake.intake();
        } else if (gamepad1.right_trigger > 0.1) {
            intake.outtake();
        } else {
            intake.off();
        }

        // ---------------- Flower servo ----------------
        if (gamepad1.aWasPressed()) flower.collect();
        if (gamepad1.bWasPressed()) flower.stow();

        // ---------------- Telemetry ----------------
        telemetry.addData("Drive mode", fieldCentric ? "FIELD-centric" : "ROBOT-centric");
        telemetry.addData("X (in)", "%.2f", pose.x());
        telemetry.addData("Y (in)", "%.2f", pose.y());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("Intake power", "%.2f", intake.getPower());
        telemetry.addData("Flower servo", FlowerServo.positionsSet() ? flower.state() : "positions not set");
        telemetry.addData("Loop (ms)", "%.1f", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.update();
    }

    @Override
    public void stop() {
        drivetrain.stop();
        intake.off();
    }
}
