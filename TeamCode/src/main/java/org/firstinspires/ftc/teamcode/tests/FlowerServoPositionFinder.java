package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.sub_systems.FlowerServo;

/**
 * Finds the flower servo's positions.
 *
 * The servo is NOT powered until you press A. When you press A it jumps to START_POSITION, so
 * make sure the mechanism can move freely there (or loosen the horn) before pressing it.
 *
 *   A            enable the servo at START_POSITION
 *   Dpad up/down    +/- 0.01        Bumpers right/left  +/- 0.05
 *   X            remember the current position as STOWED
 *   Y            remember the current position as COLLECT
 *
 * Copy the two numbers shown into FlowerServo.STOWED and FlowerServo.COLLECT.
 */
@TeleOp(name = "Flower Servo Position Finder", group = "Test")
public class FlowerServoPositionFinder extends OpMode {
    public static double START_POSITION = 0.5;

    private Servo servo;
    private boolean enabled = false;
    private double position = START_POSITION;
    private double stowed = Double.NaN, collect = Double.NaN;

    @Override
    public void init() {
        servo = hardwareMap.get(Servo.class, FlowerServo.HARDWARE_NAME);
        telemetry.addLine("Press A after start to power the servo at " + START_POSITION);
    }

    @Override
    public void loop() {
        if (gamepad1.aWasPressed()) enabled = true;

        if (gamepad1.dpadUpWasPressed()) position += 0.01;
        if (gamepad1.dpadDownWasPressed()) position -= 0.01;
        if (gamepad1.rightBumperWasPressed()) position += 0.05;
        if (gamepad1.leftBumperWasPressed()) position -= 0.05;
        position = Range.clip(position, 0.0, 1.0);

        if (enabled) servo.setPosition(position);

        if (gamepad1.xWasPressed()) stowed = position;
        if (gamepad1.yWasPressed()) collect = position;

        telemetry.addData("Servo", enabled ? "ENABLED" : "off (press A)");
        telemetry.addData("Position", "%.3f", position);
        telemetry.addData("STOWED (X)", Double.isNaN(stowed) ? "-" : String.format("%.3f", stowed));
        telemetry.addData("COLLECT (Y)", Double.isNaN(collect) ? "-" : String.format("%.3f", collect));
        telemetry.update();
    }
}
