package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Reads the Pinpoint directly (no Pedro, no AutoTune) so you can see whether the hardware works.
 *
 * Values update during INIT too, so you don't even need to press start.
 *   - Push the robot forward: "Raw X ticks" should change by roughly 1,000+ per 2 inches.
 *   - Push it sideways:      "Raw Y ticks" should change the same way.
 *   - Spin each pod wheel by hand: only its own counter should move.
 * Press A (after start) to zero everything.
 */
@TeleOp(name = "Pinpoint Check", group = "Test")
public class PinpointCheck extends OpMode {
    private GoBildaPinpointDriver pinpoint;

    @Override
    public void init() {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setOffsets(0, 0, DistanceUnit.INCH);
        pinpoint.resetPosAndIMU(); // keep the robot still for ~0.5 s after INIT
    }

    @Override
    public void init_loop() {
        show();
    }

    @Override
    public void loop() {
        if (gamepad1.aWasPressed()) pinpoint.resetPosAndIMU();
        show();
    }

    private void show() {
        pinpoint.update();
        telemetry.addData("Status", pinpoint.getDeviceStatus());
        telemetry.addData("Raw X ticks (forward pod)", pinpoint.getEncoderX());
        telemetry.addData("Raw Y ticks (strafe pod)", pinpoint.getEncoderY());
        telemetry.addData("X (in)", "%.2f", pinpoint.getPosX(DistanceUnit.INCH));
        telemetry.addData("Y (in)", "%.2f", pinpoint.getPosY(DistanceUnit.INCH));
        telemetry.addData("Heading (deg)", "%.1f", pinpoint.getHeading(AngleUnit.DEGREES));
        telemetry.update();
    }
}
