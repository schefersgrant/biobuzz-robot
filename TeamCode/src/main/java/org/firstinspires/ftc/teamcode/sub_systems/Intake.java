package org.firstinspires.ftc.teamcode.sub_systems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Two-motor intake. The motors are mechanically linked, so they must ALWAYS get the same
 * command and their directions must agree, or they will fight each other.
 * Check the directions with the "Intake Direction Check" OpMode before running both together.
 */
public class Intake {
    public static double INTAKE_POWER = 1.0;
    public static double OUTTAKE_POWER = -1.0;

    // Directions: a positive power must pull game pieces IN. The motors probably face each
    // other, so one of them is likely reversed. Verify, then edit these two lines.
    public static DcMotorSimple.Direction LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static DcMotorSimple.Direction RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;

    public final DcMotorEx left, right;

    public Intake(HardwareMap hardwareMap) {
        left = hardwareMap.get(DcMotorEx.class, "e2");
        right = hardwareMap.get(DcMotorEx.class, "c2");

        for (DcMotorEx m : new DcMotorEx[]{left, right}) {
            // Open-loop: two velocity loops on one linked shaft can fight each other.
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        left.setDirection(LEFT_DIRECTION);
        right.setDirection(RIGHT_DIRECTION);
        off();
    }

    /** Sends the same power to both motors. Positive = intake. */
    public void setPower(double power) {
        left.setPower(power);
        right.setPower(power);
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
}
