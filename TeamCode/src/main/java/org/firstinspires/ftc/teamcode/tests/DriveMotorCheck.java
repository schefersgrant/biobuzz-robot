package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Spins ONE drive wheel at a time, slowly, using the names and directions in Constants.
 * Prop the robot up so the wheels are off the ground.
 *
 * Hold:  X = front-left   Y = front-right   A = back-left   B = back-right
 *        Dpad UP = all four at once (compare the free-spin velocities: they should be within a
 *        few percent of each other; a noticeably slower wheel has more drag in its gears/belt)
 *
 * Every wheel must spin so the robot would roll FORWARD. If one spins backward, flip that
 * wheel's direction in Constants.drivetrainConfig. If the wrong wheel spins, its name is wrong.
 */
@TeleOp(name = "Drive Motor Check", group = "Test")
public class DriveMotorCheck extends OpMode {
    public static double TEST_POWER = 0.25;
    private DcMotorEx fl, fr, bl, br;

    @Override
    public void init() {
        fl = setup(Constants.drivetrainConfig.frontLeftName.get(), Constants.drivetrainConfig.frontLeftDirection.get());
        fr = setup(Constants.drivetrainConfig.frontRightName.get(), Constants.drivetrainConfig.frontRightDirection.get());
        bl = setup(Constants.drivetrainConfig.backLeftName.get(), Constants.drivetrainConfig.backLeftDirection.get());
        br = setup(Constants.drivetrainConfig.backRightName.get(), Constants.drivetrainConfig.backRightDirection.get());
        telemetry.addLine("Hold X = FL, Y = FR, A = BL, B = BR. Each should spin FORWARD.");
    }

    private DcMotorEx setup(String name, com.qualcomm.robotcore.hardware.DcMotorSimple.Direction dir) {
        DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
        m.setDirection(dir);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return m;
    }

    @Override
    public void loop() {
        boolean all = gamepad1.dpad_up;
        fl.setPower(gamepad1.x || all ? TEST_POWER : 0);
        fr.setPower(gamepad1.y || all ? TEST_POWER : 0);
        bl.setPower(gamepad1.a || all ? TEST_POWER : 0);
        br.setPower(gamepad1.b || all ? TEST_POWER : 0);
        telemetry.addData("Front-left  (" + Constants.drivetrainConfig.frontLeftName.get() + ")", gamepad1.x ? "ON" : "-");
        telemetry.addData("Front-right (" + Constants.drivetrainConfig.frontRightName.get() + ")", gamepad1.y ? "ON" : "-");
        telemetry.addData("Back-left   (" + Constants.drivetrainConfig.backLeftName.get() + ")", gamepad1.a ? "ON" : "-");
        telemetry.addData("Back-right  (" + Constants.drivetrainConfig.backRightName.get() + ")", gamepad1.b ? "ON" : "-");
        telemetry.addLine("Velocity (ticks/s, 0 if no encoder cable):");
        telemetry.addData("  FL", "%.0f", fl.getVelocity());
        telemetry.addData("  FR", "%.0f", fr.getVelocity());
        telemetry.addData("  BL", "%.0f", bl.getVelocity());
        telemetry.addData("  BR", "%.0f", br.getVelocity());
        telemetry.update();
    }
}
