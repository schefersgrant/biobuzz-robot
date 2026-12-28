package org.firstinspires.ftc.teamcode.sub_systems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Launcher flywheel (Control Hub motor 3).
 *
 * Two ways to drive it:
 *   setPower(p)             open loop, applied immediately (used by Launcher Test)
 *   setTargetVelocity(v)    closed-loop speed control; call update() every loop
 *
 * Speed control (tune with Launcher Tuner), all velocities in encoder ticks per second:
 *   power = (kV * target + kS) * (12 V / battery V)  +  kP * (target - velocity)
 * The feedforward (kV, kS) does most of the work: it's the power that holds the target speed.
 * Scaling it by battery voltage keeps the speed the same on a fresh or tired battery.
 * kP only corrects what's left, mainly the dip when a ball goes through.
 */
public class Launcher {
    public static final String MOTOR_NAME = "c3";

    /** Positive power must spin the flywheel in the direction that launches pieces. */
    public static DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.REVERSE; // verified in Launcher Test

    /** Encoder ticks per MOTOR revolution, only used to show RPM. 28 = goBILDA 1:1 / bare motor. */
    public static double TICKS_PER_REV = 28; // TODO: set for your launcher motor

    // ---------------- Speed-control gains (tune with Launcher Tuner) ----------------
    public static double kV = 0.0;      // power per tick/s at 12 V (measure in the tuner first)
    public static double kS = 0.0;      // power to overcome friction at 12 V
    public static double kP = 0.0005;   // power per tick/s of error
    public static double NOMINAL_VOLTAGE = 12.0;
    /** At speed when within this fraction of the target (0.03 = 3%). */
    public static double READY_TOLERANCE = 0.03;
    /** Velocity smoothing, 0..1. Higher = smoother but slower to react. */
    public static double VELOCITY_FILTER = 0.3;
    /** Never drive the flywheel backwards to slow it down: let it coast instead. */
    public static boolean ALLOW_REVERSE_POWER = false;

    // ---------------- Match use (TeleOp + autonomous) ----------------
    /** Shot speed in ticks/s, used once speed control is tuned (kV > 0). TODO: distance table. */
    public static double SHOT_SPEED = 1500;
    /** Open-loop power used for shots while kV is still 0 (speed control not tuned yet). */
    public static double SHOT_OPEN_LOOP_POWER = 0.6;
    /** Open loop can't check speed, so "ready" = this long after spinning up. */
    public static double OPEN_LOOP_SPINUP_S = 1.5;

    public enum Mode { OFF, OPEN_LOOP, VELOCITY }

    public final DcMotorEx motor;
    private final VoltageSensor battery;

    private Mode mode = Mode.OFF;
    private double targetVelocity = 0;
    private double filteredVelocity = 0;
    private double lastPower = 0, voltage = NOMINAL_VOLTAGE;
    private boolean spinning = false;
    private final ElapsedTime spinTimer = new ElapsedTime();

    public Launcher(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        motor.setDirection(DIRECTION);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // we run our own controller
        // FLOAT: let the flywheel coast down instead of braking it hard against the gearbox.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        battery = hardwareMap.voltageSensor.iterator().next();
        off();
    }

    // ================= Commands =================

    /** Open loop. Applied immediately; no update() needed. */
    public void setPower(double power) {
        mode = Mode.OPEN_LOOP;
        lastPower = power;
        motor.setPower(power);
    }

    /** Closed-loop speed, in encoder ticks per second. Call update() every loop. */
    public void setTargetVelocity(double ticksPerSecond) {
        mode = Mode.VELOCITY;
        targetVelocity = ticksPerSecond;
    }

    public void setTargetRpm(double rpm) {
        setTargetVelocity(rpm * TICKS_PER_REV / 60.0);
    }

    /**
     * Spin up for shooting: speed control at {@code speed} if it's tuned, otherwise open-loop
     * {@code openLoopPower}. Call every loop while the launcher should be running.
     */
    public void spin(double speed, double openLoopPower) {
        if (!spinning) {
            spinning = true;
            spinTimer.reset();
        }
        if (speedControlTuned()) {
            setTargetVelocity(speed);
        } else {
            mode = Mode.OPEN_LOOP;
            lastPower = Range.clip(openLoopPower, 0, 1);
            motor.setPower(lastPower);
        }
    }

    /** spin() at the default shot speed / power. */
    public void spinForShot() {
        spin(SHOT_SPEED, SHOT_OPEN_LOOP_POWER);
    }

    /** True when it's OK to feed a ball: at speed, or (open loop) spun up long enough. */
    public boolean readyForShot() {
        if (!spinning) return false;
        return speedControlTuned() ? atSpeed() : spinTimer.seconds() > OPEN_LOOP_SPINUP_S;
    }

    public static boolean speedControlTuned() {
        return kV > 0;
    }

    public void off() {
        spinning = false;
        mode = Mode.OFF;
        targetVelocity = 0;
        lastPower = 0;
        motor.setPower(0);
    }

    /** Call every loop. Reads the velocity and, in VELOCITY mode, sets the motor power. */
    public void update() {
        double raw = motor.getVelocity();
        filteredVelocity = VELOCITY_FILTER * filteredVelocity + (1 - VELOCITY_FILTER) * raw;
        voltage = battery.getVoltage();

        if (mode != Mode.VELOCITY) return;

        double compensation = NOMINAL_VOLTAGE / Math.max(voltage, 6.0);
        double feedforward = (kV * targetVelocity + (targetVelocity != 0 ? kS : 0)) * compensation;
        double power = feedforward + kP * (targetVelocity - filteredVelocity);
        power = Range.clip(power, ALLOW_REVERSE_POWER ? -1 : 0, 1);

        lastPower = power;
        motor.setPower(power);
    }

    // ================= Readouts =================

    /** Smoothed velocity in ticks/s (updated by update()). */
    public double getVelocity() {
        return filteredVelocity;
    }

    /** Unfiltered velocity straight from the motor, ticks/s. */
    public double getRawVelocity() {
        return motor.getVelocity();
    }

    public double getRpm() {
        return getVelocity() / TICKS_PER_REV * 60.0;
    }

    public double getTargetVelocity() { return targetVelocity; }
    public double getError() { return targetVelocity - filteredVelocity; }
    public double getPower() { return lastPower; }
    public double getVoltage() { return voltage; }
    public Mode getMode() { return mode; }

    public double getCurrentAmps() {
        return motor.getCurrent(CurrentUnit.AMPS);
    }

    /** True when spinning at the target speed (within READY_TOLERANCE). */
    public boolean atSpeed() {
        return mode == Mode.VELOCITY && targetVelocity > 0
                && Math.abs(getError()) <= READY_TOLERANCE * targetVelocity;
    }
}
