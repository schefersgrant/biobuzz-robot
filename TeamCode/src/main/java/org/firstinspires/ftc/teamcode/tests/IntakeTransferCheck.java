package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.sub_systems.Intake;
import org.firstinspires.ftc.teamcode.sub_systems.Transfer;

/**
 * Checks the intake (stages 1-2, e2) and transfer (upper stages, c2) directions at low power.
 *
 *   Hold dpad LEFT  -> intake only: pieces should be pulled IN
 *   Hold dpad RIGHT -> transfer only: pieces should move UP toward the launcher
 *
 * If one goes the wrong way, flip DIRECTION in Intake.java or Transfer.java.
 */
@TeleOp(name = "Intake & Transfer Check", group = "Test")
public class IntakeTransferCheck extends OpMode {
    public static double TEST_POWER = 0.3;
    private Intake intake;
    private Transfer transfer;

    @Override
    public void init() {
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        telemetry.addLine("Dpad LEFT = intake (e2), dpad RIGHT = transfer (c2).");
    }

    @Override
    public void loop() {
        intake.setPower(gamepad1.dpad_left ? TEST_POWER : 0);
        transfer.setPower(gamepad1.dpad_right ? TEST_POWER : 0);

        telemetry.addData("Intake (e2) power", intake.getPower());
        telemetry.addData("Intake velocity (ticks/s)", intake.motor.getVelocity());
        telemetry.addData("Transfer (c2) power", transfer.getPower());
        telemetry.addData("Transfer velocity (ticks/s)", transfer.motor.getVelocity());
        telemetry.addData("Transfer current (A)", "%.2f", transfer.getCurrentAmps());
        telemetry.update();
    }

    @Override
    public void stop() {
        intake.off();
        transfer.off();
    }
}
