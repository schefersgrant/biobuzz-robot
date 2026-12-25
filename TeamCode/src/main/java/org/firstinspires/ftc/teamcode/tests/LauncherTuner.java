package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.sub_systems.Gate;
import org.firstinspires.ftc.teamcode.sub_systems.Intake;
import org.firstinspires.ftc.teamcode.sub_systems.Launcher;
import org.firstinspires.ftc.teamcode.sub_systems.Transfer;

/**
 * Tunes the launcher's speed control. Velocities are encoder ticks per second.
 *
 * GAMEPAD 1
 *   B              OPEN LOOP mode: dpad up/down = power +/- 0.05. Shows a kV estimate;
 *                  press Y to copy it into kV.
 *   A              SPEED mode: dpad up/down = target +/- 50, dpad right/left = +/- 250
 *   Right bumper   launcher on/off (either mode)
 *   Right trigger  hold to FIRE: opens the gate, runs transfer + intake. Release closes the gate.
 *
 * EDIT GAINS: HOLD gamepad 1's LEFT TRIGGER (or use gamepad 2, no trigger needed), then
 *   dpad up/down select a gain, dpad right/left +/- step, right/left bumper bigger/smaller step.
 *   Copy the final numbers into Launcher.java (edits are lost when the robot app restarts).
 *
 * Each time the speed dips below the ready band (a ball going through), the tuner records how
 * deep the dip was and how long it took to recover.
 */
@TeleOp(name = "Launcher Tuner", group = "Test")
public class LauncherTuner extends OpMode {
    private enum Mode { OPEN_LOOP, SPEED }

    private static final String[] GAIN_NAMES = {"kV", "kS", "kP"};
    private static final double[] STEPS = {0.01, 0.001, 0.0001, 0.00001, 0.000001};

    private Launcher launcher;
    private Transfer transfer;
    private Intake intake;
    private Gate gate;

    private Mode mode = Mode.OPEN_LOOP;
    private boolean on = false;
    private double openLoopPower = 0.5;
    private double target = 1500;
    private int gainIndex = 0, stepIndex = 3;

    private boolean wasFiring = false;
    private double fireReference = 0;

    // Dip measurement
    private final ElapsedTime clock = new ElapsedTime();
    private boolean inDip = false;
    private double dipStart = 0, dipMin = 0;
    private int dips = 0;
    private double lastDipPct = 0, lastRecoveryMs = 0, worstDipPct = 0;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        launcher = new Launcher(hardwareMap);
        transfer = new Transfer(hardwareMap);
        intake = new Intake(hardwareMap);
        gate = new Gate(hardwareMap);
        telemetry.addLine("Start in OPEN LOOP (B) to measure kV, then SPEED (A).");
    }

    @Override
    public void start() {
        gate.close();
    }

    @Override
    public void loop() {
        boolean editing = gamepad1.left_trigger > 0.5;

        // ---------- mode / on-off ----------
        if (gamepad1.bWasPressed()) mode = Mode.OPEN_LOOP;
        if (gamepad1.aWasPressed()) mode = Mode.SPEED;
        if (!editing && gamepad1.rightBumperWasPressed()) { on = !on; resetDips(); }

        if (mode == Mode.OPEN_LOOP) {
            if (!editing && gamepad1.dpadUpWasPressed()) openLoopPower = Range.clip(openLoopPower + 0.05, 0, 1);
            if (!editing && gamepad1.dpadDownWasPressed()) openLoopPower = Range.clip(openLoopPower - 0.05, 0, 1);
            if (on) launcher.setPower(openLoopPower); else launcher.off();
        } else {
            if (!editing && gamepad1.dpadUpWasPressed()) target += 50;
            if (!editing && gamepad1.dpadDownWasPressed()) target = Math.max(0, target - 50);
            if (!editing && gamepad1.dpadRightWasPressed()) target += 250;
            if (!editing && gamepad1.dpadLeftWasPressed()) target = Math.max(0, target - 250);
            if (on) launcher.setTargetVelocity(target); else launcher.off();
        }
        launcher.update();
        double vel = launcher.getVelocity();

        // kV estimate: the feedforward power (at 12 V) needed per tick/s of speed.
        double kVEstimate = vel > 50
                ? (openLoopPower * launcher.getVoltage() / Launcher.NOMINAL_VOLTAGE - Launcher.kS) / vel
                : 0;
        if (mode == Mode.OPEN_LOOP && gamepad1.yWasPressed() && kVEstimate > 0) Launcher.kV = kVEstimate;

        // ---------- fire ----------
        boolean firing = gamepad1.right_trigger > 0.5;
        if (firing && !wasFiring) fireReference = mode == Mode.SPEED ? target : vel;
        if (firing) {
            gate.open();
            transfer.feed();
            intake.intake();
        } else {
            if (wasFiring) gate.close();
            transfer.off();
            intake.off();
        }
        wasFiring = firing;

        measureDips(vel);
        editGains(editing);

        // ---------- telemetry ----------
        telemetry.addData("Mode", mode + (on ? "  (ON)" : "  (off)"));
        if (mode == Mode.OPEN_LOOP) {
            telemetry.addData("Power", "%.2f", openLoopPower);
            telemetry.addData("kV estimate (Y to apply)", "%.7f", kVEstimate);
        } else {
            telemetry.addData("Target (ticks/s)", "%.0f", target);
            telemetry.addData("Error (ticks/s)", "%.0f", launcher.getError());
            telemetry.addData("At speed", launcher.atSpeed());
        }
        telemetry.addData("Velocity (ticks/s)", "%.0f", vel);
        telemetry.addData("Raw velocity", "%.0f", launcher.getRawVelocity());
        telemetry.addData("Motor RPM", "%.0f", launcher.getRpm());
        telemetry.addData("Motor power", "%.3f", launcher.getPower());
        telemetry.addData("Battery (V)", "%.2f", launcher.getVoltage());
        telemetry.addData("Current (A)", "%.2f", launcher.getCurrentAmps());
        telemetry.addLine();
        telemetry.addData("Dips (balls)", dips);
        telemetry.addData("Last dip (%)", "%.1f", lastDipPct);
        telemetry.addData("Worst dip (%)", "%.1f", worstDipPct);
        telemetry.addData("Last recovery (ms)", "%.0f", lastRecoveryMs);
        telemetry.addLine();
        for (int i = 0; i < GAIN_NAMES.length; i++) {
            telemetry.addData((i == gainIndex ? "> " : "  ") + GAIN_NAMES[i], "%.7f", getGain(i));
        }
        telemetry.addData("Step size", "%.6f", STEPS[stepIndex]);
        telemetry.addLine(editing ? "EDITING GAINS (release left trigger to stop)" : "Hold LEFT TRIGGER to edit gains");
        telemetry.update();
    }

    /** Counts each dip below the ready band and measures its depth and recovery time. */
    private void measureDips(double vel) {
        double ref = mode == Mode.SPEED ? target : fireReference;
        if (ref <= 0) return;
        double threshold = ref * (1 - Launcher.READY_TOLERANCE);
        double now = clock.milliseconds();
        if (!inDip && vel < threshold && (mode == Mode.SPEED ? on : wasFiring)) {
            inDip = true;
            dipStart = now;
            dipMin = vel;
        } else if (inDip) {
            dipMin = Math.min(dipMin, vel);
            if (vel >= threshold) {
                inDip = false;
                dips++;
                lastDipPct = 100 * (ref - dipMin) / ref;
                worstDipPct = Math.max(worstDipPct, lastDipPct);
                lastRecoveryMs = now - dipStart;
            }
        }
    }

    private void resetDips() {
        inDip = false;
        dips = 0;
        lastDipPct = worstDipPct = lastRecoveryMs = 0;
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
            case 0: return Launcher.kV;
            case 1: return Launcher.kS;
            default: return Launcher.kP;
        }
    }

    private void setGain(int i, double v) {
        switch (i) {
            case 0: Launcher.kV = v; break;
            case 1: Launcher.kS = v; break;
            default: Launcher.kP = v; break;
        }
    }

    @Override
    public void stop() {
        launcher.off();
        transfer.off();
        intake.off();
    }
}
