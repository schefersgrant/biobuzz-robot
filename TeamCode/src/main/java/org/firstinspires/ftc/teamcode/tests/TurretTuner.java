package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.sub_systems.Launcher;
import org.firstinspires.ftc.teamcode.sub_systems.Turret;

/**
 * Turret tuning. Start with the turret pointing straight FORWARD (that becomes 0 deg).
 * The drivetrain is not powered; push/spin the robot by hand for the HOLD FIELD test.
 *
 * GAMEPAD 1: pick a mode
 *   X  MANUAL      right stick X jogs the turret (left = CCW). Use for direction + ticks checks.
 *   B  OPEN LOOP   push right stick left = +test power (CCW), right = -test power (CW),
 *                  dpad up/down change test power by 0.005. Use to find kS.
 *   A  STEP        dpad up/down +/-10 deg, dpad left/right +45/-45 deg,
 *                  left/right bumper +90/-90 deg, right stick button = 0 deg.
 *   Y  HOLD FIELD  turret holds the field direction it faced when you pressed Y.
 *   Left stick button: declare the current turret position to be 0 deg.
 *   Right trigger: launcher on/off (open loop at LAUNCHER_POWER), to check the turret with the
 *   flywheel spinning.
 *
 * EDIT GAINS: HOLD gamepad 1's LEFT TRIGGER (or use gamepad 2, no trigger needed), then
 *   dpad up/down select a gain, dpad right/left +/- step, right/left bumper bigger/smaller step.
 *   Copy the final numbers into Turret.java: edits are lost when the robot app restarts or
 *   new code is installed.
 *
 * If the turret ends up more than 10 deg past a limit it shuts off ("FAULT"). Move it back by
 * hand and press gamepad1 BACK to clear.
 */
@TeleOp(name = "Turret Tuner", group = "Test")
public class TurretTuner extends OpMode {
    private enum Mode { MANUAL, OPEN_LOOP, STEP, HOLD_FIELD }

    private static final String[] GAIN_NAMES = {"kS", "kP", "kD", "kV", "MAX_POWER"};
    private static final double[] STEPS = {0.1, 0.01, 0.001, 0.0001};

    public static double LAUNCHER_POWER = 0.6;

    private Turret turret;
    private Launcher launcher;
    private boolean launcherOn = false, lastRightTrigger = false;
    private PinpointLocalizer localizer;
    private Mode mode = Mode.MANUAL;
    private double testPower = 0.05;
    private double holdFieldDeg = 0;
    private int gainIndex = 1, stepIndex = 2;

    // Step-response measurements
    private final ElapsedTime stepTimer = new ElapsedTime();
    private double stepStartDeg = 0, overshootDeg = 0, settleTime = -1;
    private final ElapsedTime inToleranceTimer = new ElapsedTime();
    private boolean inTolerance = false;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        turret = new Turret(hardwareMap);
        launcher = new Launcher(hardwareMap);
        localizer = Constants.localizer(hardwareMap); // only used by HOLD FIELD
        telemetry.addLine("Point the turret straight forward, then press start.");
        telemetry.addData("Ticks per degree", "%.3f", Turret.TICKS_PER_DEGREE);
    }

    @Override
    public void start() {
        turret.zeroHere();
        localizer.setPose(Pose.zero());
    }

    @Override
    public void loop() {
        localizer.update();
        Pose pose = localizer.pose();
        double omega = localizer.velocity().omega;

        boolean editing = gamepad1.left_trigger > 0.5;

        // ---------- mode selection ----------
        if (gamepad1.xWasPressed()) mode = Mode.MANUAL;
        if (gamepad1.bWasPressed()) mode = Mode.OPEN_LOOP;
        if (gamepad1.aWasPressed()) { mode = Mode.STEP; step(turret.getAngle()); }
        if (gamepad1.yWasPressed()) {
            mode = Mode.HOLD_FIELD;
            holdFieldDeg = Math.toDegrees(pose.heading()) + turret.getAngle();
        }
        if (gamepad1.leftStickButtonWasPressed()) { turret.zeroHere(); step(0); }
        if (gamepad1.backWasPressed()) turret.clearFault();

        // ---------- launcher toggle (right trigger) ----------
        boolean rightTrigger = gamepad1.right_trigger > 0.5;
        if (rightTrigger && !lastRightTrigger) launcherOn = !launcherOn;
        lastRightTrigger = rightTrigger;
        launcher.setPower(launcherOn ? LAUNCHER_POWER : 0);
        launcher.update();

        // ---------- run the mode ----------
        switch (mode) {
            case MANUAL:
                turret.setManualPower(-gamepad1.right_stick_x * 0.3);
                break;
            case OPEN_LOOP:
                if (!editing && gamepad1.dpadUpWasPressed()) testPower += 0.005;
                if (!editing && gamepad1.dpadDownWasPressed()) testPower = Math.max(0, testPower - 0.005);
                double p = 0;
                if (gamepad1.right_stick_x < -0.5) p = testPower;
                if (gamepad1.right_stick_x > 0.5) p = -testPower;
                turret.setManualPower(p);
                break;
            case STEP:
                double t = turret.getTarget();
                if (editing) { measureStep(); break; }
                if (gamepad1.dpadUpWasPressed()) step(t + 10);
                if (gamepad1.dpadDownWasPressed()) step(t - 10);
                if (gamepad1.dpadLeftWasPressed()) step(t + 45);
                if (gamepad1.dpadRightWasPressed()) step(t - 45);
                if (gamepad1.leftBumperWasPressed()) step(90);
                if (gamepad1.rightBumperWasPressed()) step(-90);
                if (gamepad1.rightStickButtonWasPressed()) step(0);
                measureStep();
                break;
            case HOLD_FIELD:
                turret.holdFieldAngle(holdFieldDeg, pose, omega);
                break;
        }
        turret.update();

        editGains(editing);

        // ---------- telemetry ----------
        if (turret.isFaulted()) telemetry.addLine("!!! FAULT: turret ran past its limit. Check DIRECTION. BACK clears.");
        telemetry.addData("Mode", mode);
        telemetry.addData("Launcher", launcherOn ? String.format("ON (%.0f ticks/s)", launcher.getVelocity()) : "off (right trigger)");
        telemetry.addData("Angle (deg)", "%.2f", turret.getAngle());
        telemetry.addData("Target (deg)", "%.2f", turret.getTarget());
        telemetry.addData("Error (deg)", "%.2f", turret.getError());
        telemetry.addData("Velocity (deg/s)", "%.1f", turret.getVelocity());
        telemetry.addData("Power", "%.3f", turret.getPower());
        telemetry.addData("Current (A)", "%.2f", turret.getCurrentAmps());
        telemetry.addData("Raw ticks", turret.motor.getCurrentPosition());
        if (mode == Mode.OPEN_LOOP) telemetry.addData("Test power", "%.3f", testPower);
        if (mode == Mode.STEP) {
            telemetry.addData("Overshoot (deg)", "%.2f", overshootDeg);
            telemetry.addData("Settle time (s)", settleTime < 0 ? "-" : String.format("%.2f", settleTime));
        }
        if (mode == Mode.HOLD_FIELD) {
            telemetry.addData("Robot heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
            telemetry.addData("Robot turn rate (deg/s)", "%.1f", Math.toDegrees(omega));
        }
        telemetry.addLine();
        for (int i = 0; i < GAIN_NAMES.length; i++) {
            telemetry.addData((i == gainIndex ? "> " : "  ") + GAIN_NAMES[i], "%.4f", getGain(i));
        }
        telemetry.addData("Step size", STEPS[stepIndex]);
        telemetry.addLine(editing ? "EDITING GAINS (release left trigger to stop)" : "Hold LEFT TRIGGER to edit gains");
        telemetry.update();
    }

    private void step(double target) {
        stepStartDeg = turret.getAngle();
        turret.setTarget(target);
        overshootDeg = 0;
        settleTime = -1;
        inTolerance = false;
        stepTimer.reset();
    }

    private void measureStep() {
        double target = turret.getTarget(), angle = turret.getAngle();
        // Overshoot = how far past the target it went, in the direction of travel.
        double past = (angle - target) * Math.signum(target - stepStartDeg);
        overshootDeg = Math.max(overshootDeg, past);
        // Settled = within tolerance continuously for 0.25 s.
        boolean nowIn = Math.abs(target - angle) < Turret.AT_TARGET_DEG;
        if (nowIn && !inTolerance) inToleranceTimer.reset();
        inTolerance = nowIn;
        if (settleTime < 0 && inTolerance && inToleranceTimer.seconds() > 0.25) {
            settleTime = stepTimer.seconds() - 0.25;
        }
    }

    /**
     * Gain editing: gamepad 2's dpad/bumpers always edit gains; gamepad 1's do too while its
     * LEFT TRIGGER is held (so one controller is enough).
     */
    private void editGains(boolean editing) {
        boolean up = (editing && gamepad1.dpadUpWasPressed()) | gamepad2.dpadUpWasPressed();
        boolean down = (editing && gamepad1.dpadDownWasPressed()) | gamepad2.dpadDownWasPressed();
        boolean right = (editing && gamepad1.dpadRightWasPressed()) | gamepad2.dpadRightWasPressed();
        boolean left = (editing && gamepad1.dpadLeftWasPressed()) | gamepad2.dpadLeftWasPressed();
        boolean bigger = (editing && gamepad1.rightBumperWasPressed()) | gamepad2.rightBumperWasPressed();
        boolean smaller = (editing && gamepad1.leftBumperWasPressed()) | gamepad2.leftBumperWasPressed();

        if (up) gainIndex = (gainIndex + GAIN_NAMES.length - 1) % GAIN_NAMES.length;
        if (down) gainIndex = (gainIndex + 1) % GAIN_NAMES.length;
        if (bigger) stepIndex = Math.max(0, stepIndex - 1);
        if (smaller) stepIndex = Math.min(STEPS.length - 1, stepIndex + 1);
        double delta = 0;
        if (right) delta = STEPS[stepIndex];
        if (left) delta = -STEPS[stepIndex];
        if (delta != 0) setGain(gainIndex, Math.max(0, getGain(gainIndex) + delta));
    }

    private double getGain(int i) {
        switch (i) {
            case 0: return Turret.kS;
            case 1: return Turret.kP;
            case 2: return Turret.kD;
            case 3: return Turret.kV;
            default: return Turret.MAX_POWER;
        }
    }

    private void setGain(int i, double v) {
        switch (i) {
            case 0: Turret.kS = v; break;
            case 1: Turret.kP = v; break;
            case 2: Turret.kD = v; break;
            case 3: Turret.kV = v; break;
            default: Turret.MAX_POWER = Math.min(1.0, v); break;
        }
    }

    @Override
    public void stop() {
        launcher.off();
        turret.off();
        turret.update();
    }
}
