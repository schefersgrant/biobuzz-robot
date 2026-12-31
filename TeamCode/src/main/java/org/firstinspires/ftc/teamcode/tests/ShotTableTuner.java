package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Field;
import org.firstinspires.ftc.teamcode.Field.Basket;
import org.firstinspires.ftc.teamcode.OpModeStorage.Alliance;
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
 * Two target modes, picked during INIT with dpad left/right:
 *
 *   FIELD  (real field): aims at the real HIVE CELL from Field.java, bank-adjusted, exactly like
 *          TeleOp, so the recorded distances match what TeleOp looks up. Start the robot pushed
 *          into the corner given by FIELD_START (blue coordinates; mirrored for red). Pick the
 *          alliance (X blue / B red) and the upward CELL (Y) during INIT too.
 *   MOCK   (your own target): put the robot at its start spot facing +X, measure where the middle
 *          of the target's opening is relative to the robot's centre and enter it as TARGET_X
 *          (forward) / TARGET_Y (left), in inches. The robot's position at INIT is (0, 0).
 *
 * Either way, the turret must be on its alignment mark at INIT.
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
 *   X               robot is back at its start spot: reset position to the start pose
 *   Back            turret auto-aim on/off (off = turret holds straight forward)
 *
 * Recorded points work straight away in TeleOp/auto until the robot app restarts. To keep them,
 * copy the two "Paste into ShotTable.java" lines into ShotTable.java.
 *
 * Needs the launcher's speed control tuned first (Launcher.kV > 0).
 */
@TeleOp(name = "Shot Table Tuner", group = "Test")
public class ShotTableTuner extends OpMode {
    /** MOCK mode: target opening centre relative to the robot's start position, inches. */
    public static double TARGET_X = 48;
    public static double TARGET_Y = 0;

    /**
     * FIELD mode start pose (BLUE coordinates, degrees; mirrored for red): the robot's centre
     * when pushed into the bottom-left corner. (0, 0) is the corner point itself, so the centre
     * sits half the robot's width / length out from the walls. 14 x 15 in robot facing +Y.
     * If the Pinpoint's tracking centre isn't the middle of the robot, adjust these.
     */
    public static double[] FIELD_START = {7.0, 7.5, 90};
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
    private boolean fieldMode = false;
    private Alliance alliance = Alliance.BLUE;
    private Basket basket = Basket.A;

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
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpadLeftWasPressed() || gamepad1.dpadRightWasPressed()) fieldMode = !fieldMode;
        if (gamepad1.xWasPressed()) alliance = Alliance.BLUE;
        if (gamepad1.bWasPressed()) alliance = Alliance.RED;
        if (gamepad1.yWasPressed()) basket = basket.other();

        telemetry.addData("Target mode (dpad L/R)", fieldMode ? "FIELD (real HIVE CELL)" : "MOCK (your own target)");
        if (fieldMode) {
            Pose s = startPose();
            telemetry.addData("Alliance (X blue / B red)", alliance);
            telemetry.addData("Upward CELL (Y)", basket);
            telemetry.addData("Start robot at", "x %.1f  y %.1f  heading %.0f", s.x(), s.y(), Math.toDegrees(s.heading()));
        } else {
            telemetry.addData("Target (in)", "forward %.1f, left %.1f of the robot", TARGET_X, TARGET_Y);
        }
        if (!Launcher.speedControlTuned()) {
            telemetry.addLine("WARNING: Launcher.kV is 0. Tune speed control (Launcher Tuner) first.");
        }
        telemetry.update();
    }

    @Override
    public void start() {
        localizer.setPose(startPose());
        gate.close();
    }

    private Pose startPose() {
        return fieldMode
                ? Field.poses(alliance).of(FIELD_START[0], FIELD_START[1], FIELD_START[2])
                : Pose.zero();
    }

    /** Where to aim from {@code pose}: the real CELL (bank-adjusted) or the mock target. */
    private Pose target(Pose pose) {
        return fieldMode ? Field.aimPoint(alliance, basket, pose) : new Pose(TARGET_X, TARGET_Y, 0);
    }

    @Override
    public void loop() {
        localizer.update();
        Pose pose = localizer.pose();
        double omega = localizer.velocity().omega;
        Pose target = target(pose);
        double distance = Math.hypot(target.x() - pose.x(), target.y() - pose.y());

        // ---------- drive ----------
        drivetrain.drive(new DrivePowers(
                -gamepad1.left_stick_y * DRIVE_SCALE,
                -gamepad1.left_stick_x * DRIVE_SCALE,
                -gamepad1.right_stick_x * DRIVE_SCALE), true);
        if (gamepad1.xWasPressed()) { localizer.setPose(startPose()); lastAction = "position reset to start"; }

        // ---------- turret ----------
        if (gamepad1.backWasPressed()) autoAim = !autoAim;
        if (autoAim) turret.aimAt(target.x(), target.y(), pose, omega); else turret.setTarget(0);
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
        telemetry.addData("Target", fieldMode
                ? String.format("%s CELL %s, aim point (%.1f, %.1f)", alliance, basket, target.x(), target.y())
                : String.format("mock at (%.1f, %.1f)", target.x(), target.y()));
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
