package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.sub_systems.Gate;
import org.firstinspires.ftc.teamcode.sub_systems.Intake;
import org.firstinspires.ftc.teamcode.sub_systems.Launcher;
import org.firstinspires.ftc.teamcode.sub_systems.ShotTable;
import org.firstinspires.ftc.teamcode.sub_systems.Transfer;
import org.firstinspires.ftc.teamcode.sub_systems.Turret;

/**
 * Builds the distance -> launcher speed table (ShotTable) against a target you set up yourself.
 *
 * SETUP: put the robot at its start spot facing +X (straight at the target is easiest), turret on
 * its alignment mark. Measure where the middle of the target's opening is relative to the robot's
 * centre and enter it as TARGET_X (forward) / TARGET_Y (left), in inches. The robot's position at
 * INIT is (0, 0), heading 0.
 *
 * GAMEPAD 1
 *   Sticks          drive (robot-centric, half speed) to a new distance
 *   Right bumper    launcher on/off
 *   Dpad up/down    speed +/- 25 ticks/s     Dpad right/left   +/- 100
 *   Left trigger    hold: intake (load pieces)
 *   Right trigger   hold: FIRE (gate open + transfer + intake); release closes the gate
 *   A               RECORD this distance + speed (replaces a point within 3 in)
 *   B               delete the recorded point nearest this distance
 *   Y               TABLE mode on/off: launcher uses the table's speed for this distance, to
 *                   check in-between distances. Dpad speed changes are off in TABLE mode.
 *   X               robot is back at its start spot: reset position to (0, 0, 0)
 *   Back            turret auto-aim on/off (off = turret holds straight forward)
 *
 * Recorded points work straight away in TeleOp/auto until the robot app restarts. To keep them,
 * copy the two "Paste into ShotTable.java" lines into ShotTable.java.
 *
 * Needs the launcher's speed control tuned first (Launcher.kV > 0).
 */
@TeleOp(name = "Shot Table Tuner", group = "Test")
public class ShotTableTuner extends OpMode {
    /** Target opening centre relative to the robot's start position, inches. */
    public static double TARGET_X = 48;
    public static double TARGET_Y = 0;
    public static double DRIVE_SCALE = 0.5;
    public static double MERGE_IN = 3;

    private Mecanum drivetrain;
    private PinpointLocalizer localizer;
    private Launcher launcher;
    private Turret turret;
    private Gate gate;
    private Transfer transfer;
    private Intake intake;

    private boolean launcherOn = false, tableMode = false, autoAim = true, wasFiring = false;
    private double speed = Launcher.SHOT_SPEED;
    private String lastAction = "";

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        drivetrain = Constants.drivetrain(hardwareMap);
        localizer = Constants.localizer(hardwareMap);
        launcher = new Launcher(hardwareMap);
        turret = new Turret(hardwareMap);
        turret.zeroHere(); // turret must be on its alignment mark
        gate = new Gate(hardwareMap);
        transfer = new Transfer(hardwareMap);
        intake = new Intake(hardwareMap);
        telemetry.addData("Target (in)", "forward %.1f, left %.1f", TARGET_X, TARGET_Y);
        if (!Launcher.speedControlTuned()) {
            telemetry.addLine("WARNING: Launcher.kV is 0. Tune speed control (Launcher Tuner) first.");
        }
    }

    @Override
    public void start() {
        localizer.setPose(Pose.zero());
        gate.close();
    }

    @Override
    public void loop() {
        localizer.update();
        Pose pose = localizer.pose();
        double omega = localizer.velocity().omega;
        double distance = Math.hypot(TARGET_X - pose.x(), TARGET_Y - pose.y());

        // ---------- drive ----------
        drivetrain.drive(new DrivePowers(
                -gamepad1.left_stick_y * DRIVE_SCALE,
                -gamepad1.left_stick_x * DRIVE_SCALE,
                -gamepad1.right_stick_x * DRIVE_SCALE), true);
        if (gamepad1.xWasPressed()) { localizer.setPose(Pose.zero()); lastAction = "position reset to start"; }

        // ---------- turret ----------
        if (gamepad1.backWasPressed()) autoAim = !autoAim;
        if (autoAim) turret.aimAt(TARGET_X, TARGET_Y, pose, omega); else turret.setTarget(0);
        turret.update();

        // ---------- launcher ----------
        if (gamepad1.rightBumperWasPressed()) launcherOn = !launcherOn;
        if (gamepad1.yWasPressed()) tableMode = !tableMode;
        if (!tableMode) {
            if (gamepad1.dpadUpWasPressed()) speed += 25;
            if (gamepad1.dpadDownWasPressed()) speed = Math.max(0, speed - 25);
            if (gamepad1.dpadRightWasPressed()) speed += 100;
            if (gamepad1.dpadLeftWasPressed()) speed = Math.max(0, speed - 100);
        }
        double commanded = tableMode ? ShotTable.speedFor(distance) : speed;
        if (launcherOn) launcher.setTargetVelocity(commanded); else launcher.off();
        launcher.update();

        // ---------- record ----------
        if (gamepad1.aWasPressed()) {
            ShotTable.put(distance, commanded, MERGE_IN);
            lastAction = String.format("recorded %.1f in -> %.0f", distance, commanded);
        }
        if (gamepad1.bWasPressed() && !ShotTable.isEmpty()) {
            ShotTable.removeNearest(distance);
            lastAction = "deleted the point nearest " + String.format("%.1f in", distance);
        }

        // ---------- feed ----------
        boolean firing = gamepad1.right_trigger > 0.5;
        if (firing) {
            gate.open();
            transfer.feed();
            intake.intake();
        } else {
            if (wasFiring) gate.close();
            transfer.off();
            if (gamepad1.left_trigger > 0.1) intake.intake(); else intake.off();
        }
        wasFiring = firing;

        // ---------- telemetry ----------
        telemetry.addData("Distance to target (in)", "%.1f", distance);
        telemetry.addData("Mode", tableMode ? "TABLE (speed from table)" : "MANUAL (dpad sets speed)");
        telemetry.addData("Launcher", launcherOn ? "ON" : "off (right bumper)");
        telemetry.addData("  speed target", "%.0f", commanded);
        telemetry.addData("  actual", "%.0f  %s", launcher.getVelocity(), launcher.atSpeed() ? "AT SPEED" : "");
        telemetry.addData("Turret", "%s  %.1f -> %.1f deg", autoAim ? "AIM" : "FORWARD", turret.getAngle(), turret.getTarget());
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        if (!lastAction.isEmpty()) telemetry.addData("Last", lastAction);
        telemetry.addLine();
        telemetry.addData("Table points", ShotTable.size());
        for (int i = 0; i < ShotTable.size(); i++) {
            telemetry.addData(String.format("  %5.1f in", ShotTable.DISTANCES_IN[i]), "%.0f", ShotTable.SPEEDS[i]);
        }
        if (ShotTable.outOfRange(distance)) telemetry.addLine("  (this distance is outside the table: speed is clamped)");
        telemetry.addLine("Paste into ShotTable.java:");
        telemetry.addLine(ShotTable.asCode());
        telemetry.update();
    }

    @Override
    public void stop() {
        drivetrain.stop();
        launcher.off();
        transfer.off();
        intake.off();
        turret.off();
        turret.update();
    }
}
