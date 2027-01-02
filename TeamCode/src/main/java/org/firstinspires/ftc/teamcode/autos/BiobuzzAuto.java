package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Field;
import org.firstinspires.ftc.teamcode.Field.Basket;
import org.firstinspires.ftc.teamcode.OpModeStorage;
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
 * BIOBUZZ autonomous, built from the Pedro path planner route (written for BLUE; RED is rotated 180 deg
 * automatically).
 *
 * INIT: gamepad 1 X = BLUE, B = RED, Y = switch target basket. Line the turret up with its
 * alignment mark before pressing INIT: autonomous sets the turret's zero for the whole match.
 *
 * Route (blue):  start (58, 8)  ->  point 1 (58, 18)  ->  point 2 (18, 47)
 *                ->  point 3 (58, 126)  ->  point 4 (9, 120)
 *
 * TO ADD ROBOT ACTIONS: fill in atStart() / atPoint1() ... atPoint4() below using the helper
 * commands (shoot(), intakeOn(), flowerDeploy() ...). The turret auto-aims and the launcher
 * spins the whole time, so shoot() is all you need to score.
 *
 * When it ends, the robot's pose, the alliance, the basket and the turret zero are handed to
 * BIOBUZZ TeleOp (which is preselected on the Driver Station).
 */
@Autonomous(name = "BIOBUZZ Auto", group = "Competition", preselectTeleOp = "BIOBUZZ TeleOp")
public class BiobuzzAuto extends OpMode {
    /** shoot() fires anyway if the turret/launcher aren't ready after this long. */
    public static double SHOT_TIMEOUT_MS = 2000;

    private Follower follower;
    private Intake intake;
    private Transfer transfer;
    private Gate gate;
    private Launcher launcher;
    private Turret turret;
    private FlowerServo flower;

    private Alliance alliance = OpModeStorage.alliance;
    private Basket basket = Basket.A;
    private boolean launcherOn = true;

    // Poses are built in start(), once the alliance is known.
    private Pose start, point1, point2, point3, point3Control, point4, point4Control;

    // ============================== Route ==============================

    private void buildPoses() {
        PoseFactory p = Field.poses(alliance); // degrees, rotated 180 deg for RED
        start = Field.start(alliance);         // (58, 8, 90) - kept in Field.java so TeleOp agrees
        point1 = p.of(58, 18, 90);
        point2 = p.of(18, 47, 180);
        point3Control = p.of(36, 100, 0);
        point3 = p.of(58, 126, 270);
        point4Control = p.of(34.1678, 116.4491, 0);
        point4 = p.of(9, 120, 180);
    }

    private Path path1() { return Paths.line(start, point1).linear(start, point1); }
    private Path path2() { return Paths.line(point1, point2).linear(point1, point2); }
    private Path path3() { return Paths.curve(point2, point3Control, point3).linear(point2, point3); }
    private Path path4() { return Paths.curve(point3, point4Control, point4).linear(point3, point4); }

    private Command routine() {
        return sequential(
                atStart(),
                follow(follower, path1()),
                atPoint1(),
                follow(follower, path2()),
                atPoint2(),
                follow(follower, path3()),
                atPoint3(),
                follow(follower, path4()),
                atPoint4()
        );
    }

    // ============================== ROBOT ACTIONS: fill these in ==============================
    // Each returns a Command. Examples:
    //   return shoot();
    //   return sequential(flowerDeploy(), waitMs(500), flowerStow());
    //   return intakeOn();                 // intake keeps running during the next path
    //   return sequential(intakeOff(), shoot());

    /** Before moving, at (58, 8). */
    private Command atStart() { return nothing(); }

    /** At (58, 18). */
    private Command atPoint1() { return sequential(shoot(), flowerDeploy()); } //shoots, deploys flower mechanism and goes to flower

    /** At (18, 47). */
    private Command atPoint2() { return sequential(intakeOn(), waitMs(1000), intakeOff()); } //intakes at flower, ramp stays down

    /** At (58, 126). */
    private Command atPoint3() { return sequential(flowerStow(), shoot());} //stows ramp, shoots

    /** At (9, 120), the end of the route. */
    private Command atPoint4() { return nothing(); }

    // ============================== Helper commands ==============================

    private Command nothing() {
        return instant(() -> { });
    }

    /** Wait until aimed and up to speed (max SHOT_TIMEOUT_MS), open the gate, feed, close. */
    private Command shoot() {
        return sequential(
                race(waitUntil(this::readyToShoot), waitMs(SHOT_TIMEOUT_MS)),
                instant(gate::open),
                waitMs(Gate.OPEN_TIME_S * 1000),
                instant(() -> { intake.intake(); transfer.feed(); }),
                waitMs(Transfer.FEED_TIME_S * 1000),
                instant(() -> { gate.close(); transfer.off(); intake.off(); })
        );
    }

    private Command intakeOn() { return instant(intake::intake); }
    private Command intakeOff() { return instant(intake::off); }
    private Command flowerDeploy() { return instant(flower::collect); }
    private Command flowerStow() { return instant(flower::stow); }
    private Command launcherOff() { return instant(() -> launcherOn = false); }
    private Command switchBasket() { return instant(() -> basket = basket.other()); }

    private boolean readyToShoot() {
        return turret.isAtTarget() && launcher.readyForShot();
    }

    // ============================== OpMode ==============================

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        gate = new Gate(hardwareMap);
        launcher = new Launcher(hardwareMap);
        turret = new Turret(hardwareMap);
        turret.zeroHere(); // the turret must be on its alignment mark at INIT
        flower = new FlowerServo(hardwareMap);
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) alliance = Alliance.BLUE;
        if (gamepad1.bWasPressed()) alliance = Alliance.RED;
        if (gamepad1.yWasPressed()) basket = basket.other();
        Pose s = Field.start(alliance);
        telemetry.addData("Alliance (X blue / B red)", alliance);
        telemetry.addData("Target basket (Y)", basket);
        telemetry.addData("Place robot at", "x %.1f  y %.1f  heading %.0f", s.x(), s.y(), Math.toDegrees(s.heading()));
        telemetry.addLine("Turret was zeroed at INIT: it must have been on its alignment mark.");
        telemetry.update();
    }

    @Override
    public void start() {
        buildPoses();
        follower.setPose(start);
        gate.close();
        schedule(routine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        Pose pose = follower.pose();
        Pose goal = Field.aimPoint(alliance, basket, pose); // bank-adjusted CELL aim point
        turret.aimAt(goal.x(), goal.y(), pose, follower.velocity().omega);
        double distance = Math.hypot(goal.x() - pose.x(), goal.y() - pose.y());
        if (launcherOn) launcher.spin(ShotTable.speedFor(distance), Launcher.SHOT_OPEN_LOOP_POWER);
        else launcher.off();
        turret.update();
        launcher.update();

        saveForTeleOp(pose);

        telemetry.addData("Alliance", alliance);
        telemetry.addData("Basket", basket);
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Follower", follower.mode());
        telemetry.addData("Turret", "%.1f -> %.1f deg", turret.getAngle(), turret.getTarget());
        telemetry.addData("Launcher ready", launcher.readyForShot());
        telemetry.update();
    }

    /** Saved every loop so TeleOp gets the latest pose however autonomous ends. */
    private void saveForTeleOp(Pose pose) {
        OpModeStorage.autonomousEndPose = pose;
        OpModeStorage.poseFromAuto = true;
        OpModeStorage.alliance = alliance;
        OpModeStorage.basket = basket;
    }

    @Override
    public void stop() {
        saveForTeleOp(follower.pose());
        Scheduler.reset();
        launcher.off();
        intake.off();
        transfer.off();
        turret.off();
        turret.update();
    }
}
