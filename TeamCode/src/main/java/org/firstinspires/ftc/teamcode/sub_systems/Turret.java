package org.firstinspires.ftc.teamcode.sub_systems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * BIOBUZZ turret: goBILDA 5203 435 rpm motor, 22T pinion -> 59T turret gear.
 *
 * Conventions (match Pedro): angles in DEGREES, 0 = robot front, POSITIVE = COUNTER-CLOCKWISE
 * seen from above. The turret never wraps around: targets are clamped to MIN/MAX so it can't
 * wind up the launcher's wiring.
 *
 * Control (see TurretTuner): power = kV*targetVel + kD*(targetVel - vel) + kP*error + kS*sign(error)
 * Gains are in "motor power per degree" (kP) and "power per degree/second" (kD, kV).
 */
public class Turret {
    // ---------------- Hardware ----------------
    public static final String MOTOR_NAME = "e3"; // TODO: c3 is now the launcher; confirm port
    /** Set so that POSITIVE power turns the turret COUNTER-CLOCKWISE (seen from above). */
    public static DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD; // TODO verify

    public static final double MOTOR_TICKS_PER_REV = 384.5;      // 5203 435 rpm output shaft
    public static final double GEAR_RATIO = 59.0 / 22.0;          // turret gear / pinion
    /** ~2.86. If the tuner's half-turn check disagrees, trust the measurement and edit this. */
    public static double TICKS_PER_DEGREE = MOTOR_TICKS_PER_REV * GEAR_RATIO / 360.0;

    // ---------------- Limits ----------------
    public static double MIN_ANGLE_DEG = -160; // TODO confirm once the wiring is done
    public static double MAX_ANGLE_DEG = 160;

    // ---------------- Gains (tune with TurretTuner) ----------------
    public static double kS = 0.0;    // power to overcome friction
    public static double kP = 0.01;   // power per degree of error (10 deg error -> 0.1 power)
    public static double kD = 0.0;    // power per deg/s of velocity error (damping)
    public static double kV = 0.0;    // power per deg/s of target velocity (robot-turn feedforward)
    public static double MAX_POWER = 0.5;     // raise once tuned
    public static double DEADBAND_DEG = 0.5;  // inside this, no kP/kS: stops chatter from backlash
    public static double AT_TARGET_DEG = 1.5; // isAtTarget() tolerance
    /** Beyond a limit by this much = something is wrong (e.g. DIRECTION backwards): shut off. */
    public static double RUNAWAY_MARGIN_DEG = 10;

    // ---------------- Geometry ----------------
    /** Turret pivot relative to the robot centre, inches. +X forward, +Y left. */
    public static double PIVOT_OFFSET_X = -.624; // TODO from CAD
    public static double PIVOT_OFFSET_Y = 0.0; // TODO from CAD

    // ---------------- Homing (SWYFT SR-sense, not wired yet) ----------------
    /** Digital port name of the magnet sensor in the robot config, or "" if not wired yet. */
    public static String HOME_SENSOR_NAME = "";
    /** Turret angle when the magnet is over the sensor. "Northeast" = front-right = NEGATIVE. */
    public static double HOME_ANGLE_DEG = -150; // TODO confirm sign/value once the magnet is mounted
    public static boolean HOME_SENSOR_ACTIVE_LOW = true; // most hall sensors read LOW at the magnet

    public enum Mode { OFF, MANUAL, POSITION }

    public final DcMotorEx motor;
    private final DigitalChannel homeSensor;

    private Mode mode = Mode.OFF;
    private int zeroTicks = 0;
    private double targetDeg = 0, targetVelDeg = 0, manualPower = 0;
    private double errorDeg = 0, lastPower = 0;
    private boolean faulted = false;

    public Turret(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        motor.setDirection(DIRECTION);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // we run our own controller
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);

        homeSensor = HOME_SENSOR_NAME.isEmpty()
                ? null : hardwareMap.get(DigitalChannel.class, HOME_SENSOR_NAME);
        if (homeSensor != null) homeSensor.setMode(DigitalChannel.Mode.INPUT);
        // Until homing exists: the turret's angle at INIT is 0, so start it pointing forward.
    }

    // ================= Commands =================

    /** Robot-relative target in degrees. Clamped to the limits; never wraps. */
    public void setTarget(double degrees) {
        setTarget(degrees, 0);
    }

    /**
     * @param velocityDegPerSec how fast the target itself is moving (e.g. to cancel robot
     *                          rotation). Used as feedforward.
     */
    public void setTarget(double degrees, double velocityDegPerSec) {
        double clamped = Range.clip(degrees, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
        targetVelDeg = clamped == degrees ? velocityDegPerSec : 0; // parked at a limit: don't push
        targetDeg = clamped;
        mode = Mode.POSITION;
    }

    /**
     * Point at a field position. The robot's heading and turn rate come from the localizer
     * (pose heading in radians, omega in rad/s, both counter-clockwise positive).
     */
    public void aimAt(double goalX, double goalY, Pose robot, double robotOmegaRadPerSec) {
        double h = robot.heading();
        double px = robot.x() + PIVOT_OFFSET_X * Math.cos(h) - PIVOT_OFFSET_Y * Math.sin(h);
        double py = robot.y() + PIVOT_OFFSET_X * Math.sin(h) + PIVOT_OFFSET_Y * Math.cos(h);
        double fieldAngle = Math.atan2(goalY - py, goalX - px);
        holdFieldAngle(Math.toDegrees(fieldAngle), robot, robotOmegaRadPerSec);
    }

    /** Keep the turret pointed at a fixed FIELD angle while the robot moves and turns. */
    public void holdFieldAngle(double fieldAngleDeg, Pose robot, double robotOmegaRadPerSec) {
        double relative = wrapDeg(fieldAngleDeg - Math.toDegrees(robot.heading()));
        if (relative > MAX_ANGLE_DEG || relative < MIN_ANGLE_DEG) {
            // Target is in the dead zone behind the robot: wait at whichever limit is closer to
            // where the turret already is, so it doesn't flip back and forth.
            relative = getAngle() >= 0 ? MAX_ANGLE_DEG : MIN_ANGLE_DEG;
        }
        // Robot turning CCW at w means the turret must turn CW at w to stay on target.
        setTarget(relative, -Math.toDegrees(robotOmegaRadPerSec));
    }

    public void setManualPower(double power) {
        manualPower = power;
        mode = Mode.MANUAL;
    }

    public void off() {
        mode = Mode.OFF;
    }

    /** Re-enable after a runaway shutdown (move the turret back inside its range first). */
    public void clearFault() {
        faulted = false;
    }

    public boolean isFaulted() {
        return faulted;
    }

    /** Declare that the turret is currently at {@code degrees} (e.g. 0 when centred by hand). */
    public void rezeroAt(double degrees) {
        zeroTicks = motor.getCurrentPosition() - (int) Math.round(degrees * TICKS_PER_DEGREE);
    }

    /** Call every loop. */
    public void update() {
        double angle = getAngle();
        double vel = getVelocity();
        errorDeg = targetDeg - angle;

        if (angle > MAX_ANGLE_DEG + RUNAWAY_MARGIN_DEG || angle < MIN_ANGLE_DEG - RUNAWAY_MARGIN_DEG) {
            faulted = true; // stays off until clearFault(); check DIRECTION and the zero
        }

        double power;
        switch (mode) {
            case MANUAL:
                power = manualPower;
                break;
            case POSITION:
                power = kV * targetVelDeg + kD * (targetVelDeg - vel);
                if (Math.abs(errorDeg) > DEADBAND_DEG) {
                    power += kP * errorDeg + kS * Math.signum(errorDeg);
                }
                break;
            default:
                power = 0;
        }

        if (faulted) power = 0;
        power = Range.clip(power, -MAX_POWER, MAX_POWER);
        // Soft limits: never drive further past a limit, in any mode.
        if (angle >= MAX_ANGLE_DEG && power > 0) power = 0;
        if (angle <= MIN_ANGLE_DEG && power < 0) power = 0;

        lastPower = power;
        motor.setPower(power);
    }

    // ================= Readouts =================

    public double getAngle() {
        return (motor.getCurrentPosition() - zeroTicks) / TICKS_PER_DEGREE;
    }

    public double getVelocity() {
        return motor.getVelocity() / TICKS_PER_DEGREE;
    }

    public double getTarget() { return targetDeg; }
    public double getTargetVelocity() { return targetVelDeg; }
    public double getError() { return errorDeg; }
    public double getPower() { return lastPower; }
    public Mode getMode() { return mode; }
    public double getCurrentAmps() { return motor.getCurrent(CurrentUnit.AMPS); }

    public boolean isAtTarget() {
        return mode == Mode.POSITION && Math.abs(errorDeg) < AT_TARGET_DEG;
    }

    public boolean hasHomeSensor() { return homeSensor != null; }

    public boolean isHomeSensorTriggered() {
        if (homeSensor == null) return false;
        return homeSensor.getState() != HOME_SENSOR_ACTIVE_LOW;
    }

    public static double wrapDeg(double deg) {
        double a = deg % 360.0;
        if (a <= -180) a += 360;
        if (a > 180) a -= 360;
        return a;
    }
}
