package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.sub_systems.Gate;
import org.firstinspires.ftc.teamcode.sub_systems.Intake;
import org.firstinspires.ftc.teamcode.sub_systems.Launcher;
import org.firstinspires.ftc.teamcode.sub_systems.Transfer;

/**
 * Bench test for the launcher, transfer, gate and intake. The drivetrain and turret are not used.
 *
 * GAMEPAD 1
 *   Launcher   Right bumper     launcher on/off
 *              Dpad up/down     launcher power +/- 0.05
 *   Intake     Left trigger     hold: intake stages 1-2 only (e2)
 *   Transfer   Right trigger    hold: transfer / upper stages only (c2)
 *              Left bumper      hold: reverse intake AND transfer (clear a jam)
 *   Gate       Dpad left/right  jog the gate -/+ 0.01 (first press powers it at GATE_START)
 *              X / Y            save the current position as CLOSED / OPEN
 *              B                toggle between the saved CLOSED and OPEN positions
 *   Fire       A                hold: open gate + run transfer + intake; release closes the gate
 *
 * Gate-holds test: press B until the gate is CLOSED, then hold the left trigger. The intake
 * pushes pieces up against the gate; it should stay shut and nothing should reach the launcher.
 *
 * Saved gate positions only last until the robot app restarts: copy them into Gate.java.
 */
@TeleOp(name = "Launcher Test", group = "Test")
public class LauncherTest extends OpMode {
    public static double GATE_START = 0.5;
    public static double START_LAUNCHER_POWER = 0.5;

    private Launcher launcher;
    private Transfer transfer;
    private Intake intake;
    private Gate gate;

    private boolean launcherOn = false;
    private double launcherPower = START_LAUNCHER_POWER;
    private boolean gatePowered = false;
    private double gatePosition = GATE_START;
    private boolean wasFiring = false;
    private double peakVelocity = 0;

    @Override
    public void init() {
        launcher = new Launcher(hardwareMap);
        transfer = new Transfer(hardwareMap);
        intake = new Intake(hardwareMap);
        gate = new Gate(hardwareMap);
        telemetry.addLine("Gate stays unpowered until you press dpad left/right or B.");
        telemetry.addLine("First gate jog jumps it to " + GATE_START + ": make sure it can move freely.");
    }

    @Override
    public void loop() {
        // ---------------- Launcher ----------------
        if (gamepad1.rightBumperWasPressed()) {
            launcherOn = !launcherOn;
            peakVelocity = 0;
        }
        if (gamepad1.dpadUpWasPressed()) launcherPower = Range.clip(launcherPower + 0.05, 0, 1);
        if (gamepad1.dpadDownWasPressed()) launcherPower = Range.clip(launcherPower - 0.05, 0, 1);
        launcher.setPower(launcherOn ? launcherPower : 0);
        launcher.update(); // refreshes the velocity reading (open loop: doesn't change power)

        // ---------------- Gate ----------------
        if (gamepad1.dpadRightWasPressed()) jogGate(+0.01);
        if (gamepad1.dpadLeftWasPressed()) jogGate(-0.01);
        if (gamepad1.xWasPressed() && gatePowered) Gate.CLOSED = gatePosition;
        if (gamepad1.yWasPressed() && gatePowered) Gate.OPEN = gatePosition;
        if (gamepad1.bWasPressed() && Gate.positionsSet()) {
            gate.toggle();
            gatePowered = true;
            gatePosition = gate.state() == Gate.State.OPEN ? Gate.OPEN : Gate.CLOSED;
        }

        // ---------------- Intake / transfer / fire ----------------
        boolean firing = gamepad1.a && Gate.positionsSet();
        if (firing) {
            gate.open();
            gatePowered = true;
            gatePosition = Gate.OPEN;
            transfer.feed();
            intake.intake();
        } else {
            if (wasFiring) {
                gate.close();
                gatePosition = Gate.CLOSED;
            }
            if (gamepad1.left_bumper) {
                intake.outtake();
                transfer.reverse();
            } else {
                intake.setPower(gamepad1.left_trigger > 0.1 ? Intake.INTAKE_POWER : 0);
                transfer.setPower(gamepad1.right_trigger > 0.1 ? Transfer.FEED_POWER : 0);
            }
        }
        wasFiring = firing;

        // ---------------- Telemetry ----------------
        double vel = launcher.getVelocity();
        peakVelocity = Math.max(peakVelocity, Math.abs(vel));
        telemetry.addData("Launcher", launcherOn ? "ON" : "off");
        telemetry.addData("  power", "%.2f", launcherPower);
        telemetry.addData("  velocity (ticks/s)", "%.0f", vel);
        telemetry.addData("  peak velocity", "%.0f", peakVelocity);
        telemetry.addData("  current (A)", "%.2f", launcher.getCurrentAmps());
        telemetry.addData("Intake (e2) power", "%.2f", intake.getPower());
        telemetry.addData("Transfer (c2) power", "%.2f", transfer.getPower());
        telemetry.addData("Transfer current (A)", "%.2f", transfer.getCurrentAmps());
        telemetry.addLine();
        telemetry.addData("Gate", !gatePowered ? "unpowered" : gate.state() + String.format(" @ %.3f", gatePosition));
        telemetry.addData("  CLOSED (X)", Double.isNaN(Gate.CLOSED) ? "-" : String.format("%.3f", Gate.CLOSED));
        telemetry.addData("  OPEN (Y)", Double.isNaN(Gate.OPEN) ? "-" : String.format("%.3f", Gate.OPEN));
        if (!Gate.positionsSet()) telemetry.addLine("Save CLOSED and OPEN to enable B (toggle) and A (fire).");
        telemetry.update();
    }

    private void jogGate(double delta) {
        if (gatePowered) gatePosition = Range.clip(gatePosition + delta, 0, 1);
        gatePowered = true;
        gate.setPosition(gatePosition);
    }

    @Override
    public void stop() {
        launcher.off();
        transfer.off();
        intake.off();
    }
}
