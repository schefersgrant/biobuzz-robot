package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.sub_systems.Intake;

/**
 * Runs each intake motor ON ITS OWN at low power so you can check its direction without the
 * two linked motors fighting each other.
 *
 *   Hold dpad LEFT  -> left motor (e2) only
 *   Hold dpad RIGHT -> right motor (c2) only
 *   Hold dpad UP    -> both together (only after each one pulls IN on its own)
 *
 * Each motor alone should pull game pieces IN. If one pushes out, flip its direction in
 * Intake.java (LEFT_DIRECTION / RIGHT_DIRECTION).
 */
@TeleOp(name = "Intake Direction Check", group = "Test")
public class IntakeDirectionCheck extends OpMode {
    public static double TEST_POWER = 0.3;
    private Intake intake;

    @Override
    public void init() {
        intake = new Intake(hardwareMap);
        telemetry.addLine("Dpad LEFT = left motor, RIGHT = right motor, UP = both.");
    }

    @Override
    public void loop() {
        double l = 0, r = 0;
        if (gamepad1.dpad_left) l = TEST_POWER;
        if (gamepad1.dpad_right) r = TEST_POWER;
        if (gamepad1.dpad_up) { l = TEST_POWER; r = TEST_POWER; }
        intake.left.setPower(l);
        intake.right.setPower(r);

        telemetry.addData("Left (e2) power", l);
        telemetry.addData("Right (c2) power", r);
        telemetry.addData("Left velocity (ticks/s)", intake.left.getVelocity());
        telemetry.addData("Right velocity (ticks/s)", intake.right.getVelocity());
        telemetry.addData("Left current (A)", "%.2f",
                intake.left.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS));
        telemetry.addData("Right current (A)", "%.2f",
                intake.right.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS));
        telemetry.update();
    }

    @Override
    public void stop() {
        intake.off();
    }
}
