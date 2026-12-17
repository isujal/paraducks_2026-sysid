package org.firstinspires.ftc.teamcode.opmodes.auto.opmodes.red;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsAuto.*;
import static org.firstinspires.ftc.teamcode.sequences.auto.AutoSequences.*;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.commands.IntakeUntilFullCommand;
import org.firstinspires.ftc.teamcode.commands.PathCommand;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.newsubsystems.IntakeSS;
import org.firstinspires.ftc.teamcode.newsubsystems.ShooterSS;
import org.firstinspires.ftc.teamcode.opmodes.auto.paths.red.paraducks_red_up_2_tip_park_backup;
import org.firstinspires.ftc.teamcode.opmodes.auto.paths.red.paraducks_red_up_3_tip_park;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Locale;

/*
 * RED auto - paths: paraducks_red_up_3_tip_park.
 * Shoot pose = flower spot, then flower 2, alliance preload, park.
 *
 * Order:
 *   1 preload shot at START
 *   2 preloadToGarden + ground intake
 *   3 gardenToShoot (ramp DOWN + deploy MID at AUTO_RAMP_DOWN_GARDEN)
 *   4 shoot garden pollen
 *   5 flower intake here (no move)
 *   6 shoot flower pollen
 *   7 shootToFlower2 + flower intake (ramp UP at AUTO_RAMP_UP_TOP, DOWN + deploy MID at AUTO_RAMP_DOWN_FLOWER2)
 *   8 flower2ToShoot (ramp UP at AUTO_RAMP_UP_FLOWER2)
 *   9 shoot flower 2 pollen
 *   10 shootToAlliancePreload + ground intake
 *   11 alliancePreloadToShoot
 *   12 shoot alliance pollen
 *   13 shootToPark
 *
 * Numbers (GlobalsAuto, live on Dashboard - edits made during INIT are used):
 *   RED_UP3_TURRET_* / RED_UP3_VEL_*   turret servo (fixed, NO tracking) + shooter velocity per shoot pose
 *   AUTO_RAMP_*                    flower ramp timing, path % (_AT) or seconds (_S, _BY_SECONDS = true)
 *   AUTO_*_INTAKE_S, AUTO_*_PATH_TIMEOUT_S, AUTO_SPINUP_TIMEOUT_S, AUTO_SHOOT_EXTRA_S
 *   Shared with TeleOp (GlobalsTele): FEED_DELAY_S, CLEAR_S, SHOT_MAX_S, ALL_BROKEN_S, SHOOTER_READY_TOL, powers, servo positions.
 * INIT: safe state + turret to the START value. START: sequence built on the first loop and run once.
 * Every loop: pose saved in RobotHardware.currentPose for TeleOp.
 */
@Autonomous(name = "RED up 3 tip park", group = "Red")
public class RedUp3TipPark extends CommandOpMode {

    private final RobotHardware robot = RobotHardware.getInstance();
    private Follower follower;
    private IntakeSS intakeSS;
    private ShooterSS shooterSS;

    private boolean started = false;
    private String step = "INIT";
    private final ElapsedTime matchTimer = new ElapsedTime();

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        robot.init(hardwareMap);                       // bulk caching MANUAL
        RobotHardware.setAlliance(RobotHardware.Alliance.RED);

        follower = Constants.create(hardwareMap);
        follower.setPose(paraducks_red_up_3_tip_park.START);
        follower.update();

        intakeSS = new IntakeSS(robot);                // subsystems register themselves (periodic every loop)
        shooterSS = new ShooterSS(robot);

        initNow(intakeSS, shooterSS);                  // intake / feeder OFF, deploy + ramp UP, feedLock BLOCK, shooter OFF, hood INIT
        turretNow(robot, RED_UP3_TURRET_START);

        telemetry.addLine(String.format(Locale.US, "RED up 3 tip park ready - place the robot at (%.2f, %.2f, %.0f deg)",
                paraducks_red_up_3_tip_park.START.x(), paraducks_red_up_3_tip_park.START.y(), Math.toDegrees(paraducks_red_up_3_tip_park.START.heading())));
        telemetry.update();
    }

    @Override
    public void run() {
        if (!started) {
            started = true;
            matchTimer.reset();
            schedule(new SequentialCommandGroup(
                    sequence(),
                    step("DONE"),
                    intakeSS.flowerCommand(IntakeSS.FLOWER.UP)));
        }

        robot.clearBulkCache();
        robot.update();                                // loop time + battery (shooter PIDF)
        follower.update();
        super.run();                                   // commands + subsystem periodic()
        Pose pose = follower.pose();
        RobotHardware.currentPose = pose;              // TeleOp starts here

        telemetry.addData("Step", step);
        telemetry.addData("Time", "%.1f s", matchTimer.seconds());
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Following", follower.following());
        telemetry.addData("Shooter", "%s  target %.0f  v %.0f  ready %s",
                shooterSS.shooter, shooterSS.target, shooterSS.velocity, shooterSS.isReadyToShoot());
        telemetry.addData("Intake", "%s  feeder %s  deploy %s  ramp %s  feedLock %s",
                intakeSS.intake, intakeSS.feeder, intakeSS.deploy, intakeSS.flower, intakeSS.feedLock);
        telemetry.addData("Empty (b1-b5 clear)", robot.isEmpty());
        telemetry.addData("Loop", "%.1f ms", robot.loopTimeMs);
        telemetry.update();
    }

    @Override
    public void reset() {
        if (follower != null) RobotHardware.currentPose = follower.pose();
        robot.stopAll();
        super.reset();
    }

    /** Shows the step name on telemetry. */
    private Command step(String name) {
        return new InstantCommand(() -> step = name);
    }

    private Command sequence() {
        final boolean[] flower2Down = {false};   // set when the ramp goes DOWN on shootToFlower2
        return new SequentialCommandGroup(
                step("1 preload shot at START"),
                aimAt(robot, shooterSS, () -> RED_UP3_TURRET_START, () -> RED_UP3_VEL_START),
                speedThenShoot(robot, intakeSS, shooterSS),

                step("2 garden + ground intake"),
//                groundIntake(robot, intakeSS, follower, paraducks_red_up_3_tip_park.preloadToGarden(), AUTO_PATH_TIMEOUT_S, AUTO_GARDEN_INTAKE_S),
                groundIntakeWithSpeed(robot, intakeSS, follower, paraducks_red_up_2_tip_park_backup.preloadToGarden(), AUTO_PATH_TIMEOUT_S, AUTO_GARDEN_INTAKE_S,AUTO_GARDEN_SPEED),

                step("3 gardenToShoot (ramp DOWN + deploy MID before arriving)"),
                new ParallelCommandGroup(
                        new PathCommand(follower, paraducks_red_up_3_tip_park.gardenToShoot(), AUTO_LONG_PATH_TIMEOUT_S),
                        aimAt(robot, shooterSS, () -> RED_UP3_TURRET_SHOOT, () -> RED_UP3_VEL_SHOOT),
                        onPath(follower, AUTO_RAMP_DOWN_GARDEN_BY_SECONDS, AUTO_RAMP_DOWN_GARDEN_AT, AUTO_RAMP_DOWN_GARDEN_S,
                                rampDownDeployMid(intakeSS))),

                step("4 shoot garden pollen"),
                speedThenShoot(robot, intakeSS, shooterSS),

                step("5 flower intake here (no move)"),
                flowerIntakeHere(robot, intakeSS, AUTO_FLOWER_INTAKE_S),

                step("6 shoot flower pollen"),
                speedThenShoot(robot, intakeSS, shooterSS),

                step("7 to flower 2 + flower intake (ramp UP, then DOWN + deploy MID before arriving)"),
                new ParallelCommandGroup(
                        new PathCommand(follower, paraducks_red_up_3_tip_park.shootToFlower2(), AUTO_LONG_PATH_TIMEOUT_S),
                        new IntakeUntilFullCommand(robot, intakeSS, follower, AUTO_FLOWER_INTAKE_S),
                        onPath(follower, AUTO_RAMP_UP_TOP_BY_SECONDS, AUTO_RAMP_UP_TOP_AT, AUTO_RAMP_UP_TOP_S,
                                new InstantCommand(() -> { if (!flower2Down[0]) intakeSS.updateState(IntakeSS.FLOWER.UP); })),
                        onPath(follower, AUTO_RAMP_DOWN_FLOWER2_BY_SECONDS, AUTO_RAMP_DOWN_FLOWER2_AT, AUTO_RAMP_DOWN_FLOWER2_S,
                                new InstantCommand(() -> {
                                    flower2Down[0] = true;            // a late UP must not lift it again
                                    intakeSS.updateState(IntakeSS.FLOWER.DOWN);
                                    intakeSS.updateState(IntakeSS.DEPLOY.MID);
                                }))),
                intakeSS.deployCommand(IntakeSS.DEPLOY.UP),          // 4 in or timeout; ramp stays DOWN

                step("8 flower 2 to shoot 2 (ramp UP on the way)"),
                new ParallelCommandGroup(
                        new PathCommand(follower, paraducks_red_up_3_tip_park.flower2ToShoot(), AUTO_PATH_TIMEOUT_S),
                        aimAt(robot, shooterSS, () -> RED_UP3_TURRET_SHOOT2, () -> RED_UP3_VEL_SHOOT2),
                        onPath(follower, AUTO_RAMP_UP_FLOWER2_BY_SECONDS, AUTO_RAMP_UP_FLOWER2_AT, AUTO_RAMP_UP_FLOWER2_S,
                                rampUp(intakeSS))),

                step("9 shoot flower 2 pollen"),
                speedThenShoot(robot, intakeSS, shooterSS),

                step("10 alliance preload + ground intake"),
                groundIntake(robot, intakeSS, follower, paraducks_red_up_3_tip_park.shootToAlliancePreload(), AUTO_PATH_TIMEOUT_S, AUTO_ALLIANCE_INTAKE_S),

                step("11 alliance preload to shoot 2"),
                new ParallelCommandGroup(
                        new PathCommand(follower, paraducks_red_up_3_tip_park.alliancePreloadToShoot(), AUTO_PATH_TIMEOUT_S),
                        aimAt(robot, shooterSS, () -> RED_UP3_TURRET_SHOOT2, () -> RED_UP3_VEL_SHOOT2)),

                step("12 shoot alliance pollen"),
                speedThenShoot(robot, intakeSS, shooterSS),

                step("13 park"),
                new ParallelCommandGroup(
                        new PathCommand(follower, paraducks_red_up_3_tip_park.shootToPark(), AUTO_PATH_TIMEOUT_S),
                        stopAllButRamp(intakeSS, shooterSS),
                        rampUp(intakeSS))
        );
    }
}
