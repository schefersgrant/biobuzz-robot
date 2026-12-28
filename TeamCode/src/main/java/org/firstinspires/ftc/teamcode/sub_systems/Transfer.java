package org.firstinspires.ftc.teamcode.sub_systems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Transfer: the upper intake stages that move pieces past the gate into the launcher
 * (Control Hub motor 2). Only runs while launching, or in reverse to clear a jam.
 */
public class Transfer {
    public static final String MOTOR_NAME = "c2";

    public static double FEED_POWER = 1.0;
    public static double REVERSE_POWER = -0.6;
    /** When shooting: how long intake + transfer run to empty the robot. */
    public static double FEED_TIME_S = 1.5;

    /** Positive power must move pieces UP toward the launcher. Re-check after the rebuild. */
    public static DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;

    public final DcMotorEx motor;

    public Transfer(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        motor.setDirection(DIRECTION);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        off();
    }

    /** Positive = toward the launcher. */
    public void setPower(double power) {
        motor.setPower(power);
    }

    public void feed() {
        setPower(FEED_POWER);
    }

    public void reverse() {
        setPower(REVERSE_POWER);
    }

    public void off() {
        setPower(0);
    }

    public double getPower() {
        return motor.getPower();
    }

    public double getCurrentAmps() {
        return motor.getCurrent(CurrentUnit.AMPS);
    }
}
