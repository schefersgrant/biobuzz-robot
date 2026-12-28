package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.OpModeStorage.Alliance;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.sub_systems.FlowerServo;
import org.firstinspires.ftc.teamcode.sub_systems.Gate;
import org.firstinspires.ftc.teamcode.sub_systems.Intake;
import org.firstinspires.ftc.teamcode.sub_systems.Launcher;
import org.firstinspires.ftc.teamcode.sub_systems.Transfer;
import org.firstinspires.ftc.teamcode.sub_systems.Turret;

/**
 * BIOBUZZ competition TeleOp.
 *
 * INIT: gamepad 1 X = BLUE alliance, B = RED (defaults to the alliance autonomous used).
 *       Line the turret up with its alignment mark unless autonomous already ran.
 *
 * GAMEPAD 1 - driving and scoring
 *   Left stick          drive (field-centric)          Right stick X   turn
 *   Right bumper        intake on/off (stages 1-2)
 *   Left trigger        hold: intake reverse
 *   Right trigger       SHOOT: waits until turret on target + launcher at speed, opens the
 *                       gate, then runs intake + transfer for FEED_TIME. Press again to cancel.
 *   A                   flower servo: deploy / stow
 *
 * GAMEPAD 2 - adjustments
 *   Back                robot-centric / field-centric toggle
 *   Start               field-centric "forward" = the way the robot faces right now
 *   Y                   FALLBACK on/off: turret locks where it is, launcher at FALLBACK speed.
 *                       Aim by turning the robot.
 *   Dpad left/right     turret trim +/- 1 deg (fallback: moves the locked angle)
 *   Dpad up/down        launcher trim +/- 2%
 *   A                   launcher on/off
 *   Right bumper        hold: run transfer in reverse (clear a jam)
 *   Left bumper         hold: jog the turret with the right stick X ...
 *   X                   ... then press X with the turret on its alignment mark to re-zero it
 *   B                   reset the robot's position to this alliance's RESET_POSE
 */
@TeleOp(name = "BIOBUZZ TeleOp", group = "Competition")
public class CompetitionTeleOp extends OpMode {

    // ======================= Field (TODO: fill in from the game manual) =======================
    // Pedro field coordinates, inches. Heading in radians, counter-clockwise positive.
    public static Pose BLUE_GOAL = new Pose(0, 144);    // TODO
    public static Pose RED_GOAL = new Pose(144, 144);   // TODO
    /** Where TeleOp thinks the robot starts when no autonomous ran first. */
    public static Pose BLUE_START = new Pose(72, 8, Math.toRadians(90));  // TODO
    public static Pose RED_START = new Pose(72, 8, Math.toRadians(90));   // TODO
    /** A spot you can push the robot into (e.g. a corner) to reset its position (gamepad 2 B). */
    public static Pose BLUE_RESET_POSE = new Pose(9, 9, Math.toRadians(90));     // TODO
    public static Pose RED_RESET_POSE = new Pose(135, 9, Math.toRadians(90));    // TODO
    /** Field direction (radians) that "stick forward" drives toward, seen from each driver station. */
    public static double BLUE_DRIVER_FORWARD = Math.toRadians(90); // TODO
    public static double RED_DRIVER_FORWARD = Math.toRadians(90);  // TODO

    // ======================= Launcher =======================
    /** Speed used until the distance table exists (ticks/s, needs Launcher speed control tuned). */
    public static double LAUNCHER_SPEED = 1500;
    /** Open-loop power used while Launcher.kV is still 0 (speed control not tuned yet). */
    public static double LAUNCHER_OPEN_LOOP_POWER = 0.6;
    public static double FALLBACK_SPEED = 1500;
    public static double FALLBACK_OPEN_LOOP_POWER = 0.6;
    /** Open loop has no speed check, so "ready" = this long after spin-up. */
    public static double OPEN_LOOP_SPINUP_S = 1.5;

    // ======================= Shooting =======================
    public static double GATE_OPEN_TIME_S = 0.15; // gate opens, then feeding starts
    public static double FEED_TIME_S = 1.5;       // how long intake + transfer run per shot

    // ======================= Intake current logging / protection =======================
    /** Turn the intake off if its current stays above this for INTAKE_STALL_TIME_S. 0 = off. */
    public static double INTAKE_STALL_AMPS = 0;
    public static double INTAKE_STALL_TIME_S = 0.5;

    private enum Shot { IDLE, WAITING, OPENING, FEEDING }

    private Follower follower;
    private Intake intake;
    private Transfer transfer;
    private Gate gate;
    private Launcher launcher;
    private Turret turret;
    private FlowerServo flower;

    private Alliance alliance = OpModeStorage.alliance;
    private boolean fieldCentric = true;
    private double driverForward;
    private boolean intakeOn = false;
    private boolean launcherOn = true;
    private boolean fallback = false;
    private double fallbackAngle = 0, aimTrimDeg = 0, launcherTrim = 1.0;
    private Shot shot = Shot.IDLE;
    private boolean lastRightTrigger = false;

    private final ElapsedTime shotTimer = new ElapsedTime();
    private final ElapsedTime spinUpTimer = new ElapsedTime();
    private final ElapsedTime stallTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double intakePeakAmps = 0;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        gate = new Gate(hardwareMap);
        launcher = new Launcher(hardwareMap);
        turret = new Turret(hardwareMap); // keeps autonomous's turret zero if there was one
        flower = new FlowerServo(hardwareMap);
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) alliance = Alliance.BLUE;
        if (gamepad1.bWasPressed()) alliance = Alliance.RED;
        telemetry.addData("Alliance (X blue / B red)", alliance);
        telemetry.addData("Start pose", OpModeStorage.poseFromAuto ? "from autonomous" : "alliance START pose");
        telemetry.addData("Turret zero", OpModeStorage.turretZeroTicks != null ? "kept from earlier OpMode" : "set at INIT (line up the mark!)");
        telemetry.update();
    }

    @Override
    public void start() {
        Pose startPose = OpModeStorage.poseFromAuto
                ? OpModeStorage.autonomousEndPose
                : (alliance == Alliance.BLUE ? BLUE_START : RED_START);
        OpModeStorage.poseFromAuto = false; // use it once
        OpModeStorage.alliance = alliance;
        follower.setPose(startPose);
        driverForward = alliance == Alliance.BLUE ? BLUE_DRIVER_FORWARD : RED_DRIVER_FORWARD;
        gate.close();
        spinUpTimer.reset();
        loopTimer.reset();
    }

    @Override
    public void loop() {
        Pose pose = follower.pose();
        double omega = follower.velocity().omega;
        Pose goal = alliance == Alliance.BLUE ? BLUE_GOAL : RED_GOAL;

        handleGamepad2(pose);
        drive(pose);
        updateLauncher();
        updateTurret(pose, omega, goal);
        boolean ready = turret.isAtTarget() && launcherReady();
        updateShot(ready);
        updateIntake();

        if (gamepad1.aWasPressed()) flower.toggle();

        follower.update();
        turret.update();
        launcher.update();

        telemetryOut(pose, goal, ready);
    }

    // ============================== Driving ==============================

    private void drive(Pose pose) {
        // Pedro convention: +forward, +strafe = LEFT, +turn = counter-clockwise.
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;
        DrivePowers powers = fieldCentric
                ? ManualDrive.fieldCentric(forward, strafe, turn, pose.heading(), -driverForward)
                : new DrivePowers(forward, strafe, turn);
        follower.manual(powers);
    }

    // ============================== Gamepad 2 ==============================

    private void handleGamepad2(Pose pose) {
        if (gamepad2.backWasPressed()) fieldCentric = !fieldCentric;
        if (gamepad2.startWasPressed()) driverForward = pose.heading();

        if (gamepad2.yWasPressed()) {
            fallback = !fallback;
            fallbackAngle = turret.getAngle();
            spinUpTimer.reset();
        }
        if (gamepad2.dpadLeftWasPressed()) { if (fallback) fallbackAngle += 1; else aimTrimDeg += 1; }
        if (gamepad2.dpadRightWasPressed()) { if (fallback) fallbackAngle -= 1; else aimTrimDeg -= 1; }
        if (gamepad2.dpadUpWasPressed()) launcherTrim += 0.02;
        if (gamepad2.dpadDownWasPressed()) launcherTrim = Math.max(0.5, launcherTrim - 0.02);

        if (gamepad2.aWasPressed()) {
            launcherOn = !launcherOn;
            spinUpTimer.reset();
        }

        if (gamepad2.xWasPressed()) {
            turret.zeroHere();
            turret.clearFault();
            aimTrimDeg = 0;
            if (fallback) fallbackAngle = 0;
        }
        if (gamepad2.bWasPressed()) {
            follower.setPose(alliance == Alliance.BLUE ? BLUE_RESET_POSE : RED_RESET_POSE);
        }
    }

    // ============================== Launcher ==============================

    private boolean speedControlTuned() {
        return Launcher.kV > 0;
    }

    private void updateLauncher() {
        if (!launcherOn) {
            launcher.off();
            return;
        }
        if (speedControlTuned()) {
            launcher.setTargetVelocity((fallback ? FALLBACK_SPEED : speedForCurrentShot()) * launcherTrim);
        } else {
            launcher.setPower(Math.min(1.0, (fallback ? FALLBACK_OPEN_LOOP_POWER : LAUNCHER_OPEN_LOOP_POWER) * launcherTrim));
        }
    }

    /** TODO: replace with the distance table once the launcher is tuned (uses distanceToGoal()). */
    private double speedForCurrentShot() {
        return LAUNCHER_SPEED;
    }

    private boolean launcherReady() {
        if (!launcherOn) return false;
        return speedControlTuned() ? launcher.atSpeed() : spinUpTimer.seconds() > OPEN_LOOP_SPINUP_S;
    }

    // ============================== Turret ==============================

    private void updateTurret(Pose pose, double omega, Pose goal) {
        if (gamepad2.left_bumper) {
            turret.setManualPower(-gamepad2.right_stick_x * 0.3); // jog to the alignment mark
        } else if (fallback) {
            turret.setTarget(fallbackAngle);
        } else {
            turret.aimAt(goal.x(), goal.y(), pose, omega);
            turret.setTarget(turret.getTarget() + aimTrimDeg, turret.getTargetVelocity());
        }
    }

    private double distanceToGoal(Pose pose, Pose goal) {
        return Math.hypot(goal.x() - pose.x(), goal.y() - pose.y());
    }

    // ============================== Shooting ==============================

    private void updateShot(boolean ready) {
        boolean rightTrigger = gamepad1.right_trigger > 0.5;
        boolean pressed = rightTrigger && !lastRightTrigger;
        lastRightTrigger = rightTrigger;

        if (pressed) {
            if (shot == Shot.IDLE) {
                shot = Shot.WAITING;
            } else {
                endShot(); // second press cancels
                return;
            }
        }

        switch (shot) {
            case WAITING:
                if (ready) {
                    gate.open();
                    shotTimer.reset();
                    shot = Shot.OPENING;
                }
                break;
            case OPENING:
                if (shotTimer.seconds() > GATE_OPEN_TIME_S) {
                    shotTimer.reset();
                    shot = Shot.FEEDING;
                }
                break;
            case FEEDING:
                if (shotTimer.seconds() > FEED_TIME_S) endShot();
                break;
            default:
                break;
        }
    }

    private void endShot() {
        gate.close();
        transfer.off();
        intakeOn = false;
        shot = Shot.IDLE;
    }

    // ============================== Intake / transfer ==============================

    private void updateIntake() {
        if (gamepad1.rightBumperWasPressed()) {
            intakeOn = !intakeOn;
            intakePeakAmps = 0;
            stallTimer.reset();
        }

        if (shot == Shot.FEEDING) {
            intake.intake();
            transfer.feed();
        } else {
            if (gamepad1.left_trigger > 0.1) intake.outtake();
            else if (intakeOn) intake.intake();
            else intake.off();

            if (gamepad2.right_bumper) transfer.reverse(); else transfer.off();
        }

        // Current logging + optional stall cut-off (data for the 4-piece question).
        double amps = intake.motor.getCurrent(CurrentUnit.AMPS);
        if (intakeOn) intakePeakAmps = Math.max(intakePeakAmps, amps);
        if (INTAKE_STALL_AMPS > 0 && intakeOn && shot == Shot.IDLE) {
            if (amps < INTAKE_STALL_AMPS) stallTimer.reset();
            else if (stallTimer.seconds() > INTAKE_STALL_TIME_S) intakeOn = false;
        }
    }

    // ============================== Telemetry ==============================

    private void telemetryOut(Pose pose, Pose goal, boolean ready) {
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Drive", fieldCentric ? "FIELD-centric" : "ROBOT-centric");
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Distance to goal (in)", "%.1f", distanceToGoal(pose, goal));
        telemetry.addLine();
        telemetry.addData("FALLBACK", fallback ? "ON (turret locked, fixed speed)" : "off");
        telemetry.addData("Shot", shot + (shot == Shot.WAITING ? waitingFor() : ""));
        telemetry.addData("Ready to shoot", ready);
        telemetry.addData("Turret", "%.1f -> %.1f deg  (trim %+.0f)%s", turret.getAngle(), turret.getTarget(),
                fallback ? 0 : aimTrimDeg, turret.isFaulted() ? "  FAULT: re-zero (gp2 X)" : "");
        telemetry.addData("Launcher", launcherOn
                ? String.format("%s  %.0f ticks/s  (trim %.0f%%)", speedControlTuned() ? "SPEED" : "OPEN LOOP",
                launcher.getVelocity(), launcherTrim * 100)
                : "off (gp2 A)");
        telemetry.addLine();
        telemetry.addData("Intake", intakeOn ? "ON" : "off");
        telemetry.addData("Intake current (A)", "%.2f  (peak %.2f)", intake.motor.getCurrent(CurrentUnit.AMPS), intakePeakAmps);
        telemetry.addData("Flower", flower.state());
        telemetry.addData("Loop (ms)", "%.0f", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.update();
    }

    private String waitingFor() {
        String s = "";
        if (!turret.isAtTarget()) s += " turret";
        if (!launcherReady()) s += " launcher";
        return s.isEmpty() ? "" : "  (waiting for" + s + ")";
    }

    @Override
    public void stop() {
        launcher.off();
        intake.off();
        transfer.off();
        turret.off();
        turret.update();
    }
}
