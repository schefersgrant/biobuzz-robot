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
import org.firstinspires.ftc.teamcode.Field.Basket;
import org.firstinspires.ftc.teamcode.OpModeStorage.Alliance;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.sub_systems.FlowerServo;
import org.firstinspires.ftc.teamcode.sub_systems.Gate;
import org.firstinspires.ftc.teamcode.sub_systems.Intake;
import org.firstinspires.ftc.teamcode.sub_systems.Launcher;
import org.firstinspires.ftc.teamcode.sub_systems.ShotTable;
import org.firstinspires.ftc.teamcode.sub_systems.Transfer;
import org.firstinspires.ftc.teamcode.sub_systems.Turret;

/**
 * BIOBUZZ competition TeleOp.
 *
 * INIT: gamepad 1 X = BLUE alliance, B = RED (defaults to the alliance autonomous used).
 *       Dpad up/down: if no autonomous ran, start at the GARDEN CORNER (reset pose, default) or
 *       at the AUTO START pose.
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
 * ONE CONTROLLER: hold gamepad 1's LEFT BUMPER ("shift") and gamepad 1 does everything
 *   gamepad 2 does below (robot keeps driving). Shift + left trigger + right stick X = turret jog.
 *
 * GAMEPAD 2 - adjustments
 *   Back                robot-centric / field-centric toggle
 *   Start               field-centric "forward" = the way the robot faces right now
 *   Y                   FALLBACK on/off: turret locks where it is, launcher at FALLBACK speed.
 *                       Aim by turning the robot.
 *   Dpad left/right     turret trim +/- 1 deg (fallback: moves the locked angle)
 *   Dpad up/down        launcher trim +/- 2%
 *   A                   launcher on/off
 *   Right bumper        switch target basket A <-> B (the goal is a see-saw: when it tips,
 *                       the basket to aim at moves). Telemetry shows which one.
 *   Right trigger       hold: run transfer in reverse (clear a jam)
 *   Left bumper         hold: jog the turret with the right stick X ...
 *   X                   ... then press X with the turret on its alignment mark to re-zero it
 *   B                   reset the robot's position to this alliance's reset pose
 *
 * Field positions (goals, baskets, start/reset poses) live in Field.java, shared with autonomous.
 * Shot speed comes from ShotTable.java (distance -> speed, filled with the Shot Table Tuner);
 * open-loop power from Launcher.java; shot timing in Gate.java / Transfer.java.
 */
@TeleOp(name = "BIOBUZZ TeleOp", group = "Competition")
public class CompetitionTeleOp extends OpMode {

    // ======================= Fallback (gamepad 2 Y) =======================
    public static double FALLBACK_SPEED = 1500;          // ticks/s, once speed control is tuned
    public static double FALLBACK_OPEN_LOOP_POWER = 0.6; // until then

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
    private Basket basket = OpModeStorage.basket;
    private boolean fieldCentric = true;
    private double driverForward;
    private boolean intakeOn = false;
    private boolean launcherOn = true;
    private boolean fallback = false;
    private double fallbackAngle = 0, aimTrimDeg = 0, launcherTrim = 1.0;
    private Shot shot = Shot.IDLE;
    private boolean lastRightTrigger = false;
    private boolean shift = false;          // gamepad 1 left bumper: gamepad 1 acts as gamepad 2
    private boolean startAtCorner = true;   // no autonomous: start at the reset pose

    private final ElapsedTime shotTimer = new ElapsedTime();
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
        if (gamepad1.dpadUpWasPressed() || gamepad1.dpadDownWasPressed()) startAtCorner = !startAtCorner;
        Pose s = startAtCorner ? Field.resetPose(alliance) : Field.start(alliance);
        telemetry.addData("Alliance (X blue / B red)", alliance);
        telemetry.addData("Start pose", OpModeStorage.poseFromAuto ? "from autonomous"
                : String.format("%s (dpad up/down): x %.0f  y %.0f  heading %.0f",
                startAtCorner ? "GARDEN CORNER" : "AUTO START", s.x(), s.y(), Math.toDegrees(s.heading())));
        telemetry.addData("Turret zero", OpModeStorage.turretZeroTicks != null ? "kept from earlier OpMode" : "set at INIT (line up the mark!)");
        telemetry.update();
    }

    @Override
    public void start() {
        Pose startPose = OpModeStorage.poseFromAuto
                ? OpModeStorage.autonomousEndPose
                : (startAtCorner ? Field.resetPose(alliance) : Field.start(alliance));
        OpModeStorage.poseFromAuto = false; // use it once
        OpModeStorage.alliance = alliance;
        OpModeStorage.basket = basket;
        follower.setPose(startPose);
        driverForward = Field.driverForward(alliance);
        gate.close();
        loopTimer.reset();
    }

    @Override
    public void loop() {
        Pose pose = follower.pose();
        double omega = follower.velocity().omega;
        Pose goal = Field.aimPoint(alliance, basket, pose); // bank-adjusted CELL aim point
        shift = gamepad1.left_bumper;

        handleGamepad2(pose);
        drive(pose);
        updateLauncher(distanceToGoal(pose, goal));
        updateTurret(pose, omega, goal);
        boolean ready = turret.isAtTarget() && launcherReady();
        updateShot(ready);
        updateIntake();

        if (!shift && gamepad1.aWasPressed()) flower.toggle();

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
        double turn = gamepad1JoggingTurret() ? 0 : -gamepad1.right_stick_x;
        DrivePowers powers = fieldCentric
                ? ManualDrive.fieldCentric(forward, strafe, turn, pose.heading(), -driverForward)
                : new DrivePowers(forward, strafe, turn);
        follower.manual(powers);
    }

    // ============================== Gamepad 2 ==============================

    /** Shift + left trigger on gamepad 1: right stick X jogs the turret instead of turning. */
    private boolean gamepad1JoggingTurret() {
        return shift && gamepad1.left_trigger > 0.5;
    }

    private void handleGamepad2(Pose pose) {
        if ((gamepad2.backWasPressed() | (shift && gamepad1.backWasPressed()))) fieldCentric = !fieldCentric;
        if ((gamepad2.startWasPressed() | (shift && gamepad1.startWasPressed()))) driverForward = pose.heading();

        if ((gamepad2.yWasPressed() | (shift && gamepad1.yWasPressed()))) {
            fallback = !fallback;
            fallbackAngle = turret.getAngle();
        }
        if ((gamepad2.rightBumperWasPressed() | (shift && gamepad1.rightBumperWasPressed()))) basket = basket.other();
        if ((gamepad2.dpadLeftWasPressed() | (shift && gamepad1.dpadLeftWasPressed()))) { if (fallback) fallbackAngle += 1; else aimTrimDeg += 1; }
        if ((gamepad2.dpadRightWasPressed() | (shift && gamepad1.dpadRightWasPressed()))) { if (fallback) fallbackAngle -= 1; else aimTrimDeg -= 1; }
        if ((gamepad2.dpadUpWasPressed() | (shift && gamepad1.dpadUpWasPressed()))) launcherTrim += 0.02;
        if ((gamepad2.dpadDownWasPressed() | (shift && gamepad1.dpadDownWasPressed()))) launcherTrim = Math.max(0.5, launcherTrim - 0.02);

        if ((gamepad2.aWasPressed() | (shift && gamepad1.aWasPressed()))) launcherOn = !launcherOn;

        if ((gamepad2.xWasPressed() | (shift && gamepad1.xWasPressed()))) {
            turret.zeroHere();
            turret.clearFault();
            aimTrimDeg = 0;
            if (fallback) fallbackAngle = 0;
        }
        if ((gamepad2.bWasPressed() | (shift && gamepad1.bWasPressed()))) {
            follower.setPose(Field.resetPose(alliance));
        }
    }

    // ============================== Launcher ==============================

    private void updateLauncher(double distanceIn) {
        if (!launcherOn) {
            launcher.off();
        } else if (fallback) {
            launcher.spin(FALLBACK_SPEED * launcherTrim, FALLBACK_OPEN_LOOP_POWER * launcherTrim);
        } else {
            launcher.spin(ShotTable.speedFor(distanceIn) * launcherTrim, Launcher.SHOT_OPEN_LOOP_POWER * launcherTrim);
        }
    }

    private boolean launcherReady() {
        return launcherOn && launcher.readyForShot();
    }

    // ============================== Turret ==============================

    private void updateTurret(Pose pose, double omega, Pose goal) {
        if (gamepad2.left_bumper) {
            turret.setManualPower(-gamepad2.right_stick_x * 0.3); // jog to the alignment mark
        } else if (gamepad1JoggingTurret()) {
            turret.setManualPower(-gamepad1.right_stick_x * 0.3);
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
        boolean pressed = !shift && rightTrigger && !lastRightTrigger;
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
                if (shotTimer.seconds() > Gate.OPEN_TIME_S) {
                    shotTimer.reset();
                    shot = Shot.FEEDING;
                }
                break;
            case FEEDING:
                if (shotTimer.seconds() > Transfer.FEED_TIME_S) endShot();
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
        if (!shift && gamepad1.rightBumperWasPressed()) {
            intakeOn = !intakeOn;
            intakePeakAmps = 0;
            stallTimer.reset();
        }

        if (shot == Shot.FEEDING) {
            intake.intake();
            transfer.feed();
        } else {
            if (!shift && gamepad1.left_trigger > 0.1) intake.outtake();
            else if (intakeOn) intake.intake();
            else intake.off();

            boolean reverseTransfer = gamepad2.right_trigger > 0.5 || (shift && gamepad1.right_trigger > 0.5);
            if (reverseTransfer) transfer.reverse(); else transfer.off();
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
        if (shift) telemetry.addLine(">> SHIFT: gamepad 1 = gamepad 2 controls <<");
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Drive", fieldCentric ? "FIELD-centric" : "ROBOT-centric");
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Target basket (gp2 RB)", "%s  (x %.1f, y %.1f)", basket, goal.x(), goal.y());
        telemetry.addData("Distance to goal (in)", "%.1f", distanceToGoal(pose, goal));
        telemetry.addLine();
        telemetry.addData("FALLBACK", fallback ? "ON (turret locked, fixed speed)" : "off");
        telemetry.addData("Shot", shot + (shot == Shot.WAITING ? waitingFor() : ""));
        telemetry.addData("Ready to shoot", ready);
        telemetry.addData("Turret", "%.1f -> %.1f deg  (trim %+.0f)%s", turret.getAngle(), turret.getTarget(),
                fallback ? 0 : aimTrimDeg, turret.isFaulted() ? "  FAULT: re-zero (gp2 X)" : "");
        telemetry.addData("Launcher", launcherOn
                ? String.format("%s  %.0f ticks/s  (trim %.0f%%)", Launcher.speedControlTuned() ? "SPEED" : "OPEN LOOP",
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
