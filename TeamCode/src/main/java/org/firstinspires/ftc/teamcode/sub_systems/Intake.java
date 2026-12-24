package org.firstinspires.ftc.teamcode.sub_systems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Intake: the first two stages that pick pieces up off the field (Expansion Hub motor 2).
 * The upper stages that feed the launcher are a separate subsystem, see {@link Transfer}.
 * Picking up pieces runs ONLY this motor, so pieces already waiting in the upper stages
 * don't stall the transfer motor.
 */
public class Intake {
    public static final String MOTOR_NAME = "e2";

    public static double INTAKE_POWER = 1.0;
    public static double OUTTAKE_POWER = -1.0;

    /** Positive power must pull pieces IN. Re-check with "Intake & Transfer Check". */
    public static DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.REVERSE;

    public final DcMotorEx motor;

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        motor.setDirection(DIRECTION);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        off();
    }

    /** Positive = intake. */
    public void setPower(double power) {
        motor.setPower(power);
    }

    public void intake() {
        setPower(INTAKE_POWER);
    }

    public void outtake() {
        setPower(OUTTAKE_POWER);
    }

    public void off() {
        setPower(0);
    }

    public double getPower() {
        return motor.getPower();
    }
}
