package org.firstinspires.ftc.teamcode.sub_systems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Launcher flywheel (Control Hub motor 3). Open-loop power for now; velocity control comes
 * once the hardware is settled.
 */
public class Launcher {
    public static final String MOTOR_NAME = "c3";

    /** Positive power must spin the flywheel in the direction that launches pieces. */
    public static DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.REVERSE; // verified in Launcher Test

    public final DcMotorEx motor;

    public Launcher(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        motor.setDirection(DIRECTION);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // FLOAT: let the flywheel coast down instead of braking it hard against the gearbox.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        off();
    }

    public void setPower(double power) {
        motor.setPower(power);
    }

    public void off() {
        setPower(0);
    }

    public double getPower() {
        return motor.getPower();
    }

    /** Encoder ticks per second (0 if no encoder cable). */
    public double getVelocity() {
        return motor.getVelocity();
    }

    public double getCurrentAmps() {
        return motor.getCurrent(CurrentUnit.AMPS);
    }
}
