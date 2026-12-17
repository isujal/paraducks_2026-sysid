package org.firstinspires.ftc.teamcode.sequences.auto;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsAuto.AUTO_SHOOT_EXTRA_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsAuto.AUTO_SPINUP_TIMEOUT_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.CLEAR_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.FEED_DELAY_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.SHOT_MAX_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.TURRET_SERVO_MAX;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.TURRET_SERVO_MIN;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.ParallelRaceGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.command.WaitUntilCommand;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.commands.AtPathFraction;
import org.firstinspires.ftc.teamcode.commands.AtPathSeconds;
import org.firstinspires.ftc.teamcode.commands.IntakeUntilFullCommand;
import org.firstinspires.ftc.teamcode.commands.PathCommand;
import org.firstinspires.ftc.teamcode.commands.WaitForSensorCommand;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.newsubsystems.IntakeSS;
import org.firstinspires.ftc.teamcode.newsubsystems.ShooterSS;

import java.util.function.DoubleSupplier;

/*
 * Building blocks of the Paraducks autos (Sankalp V2 / Eureka style: one SequentialCommandGroup per auto).
 * Every call makes NEW commands (a command can't be in two groups), so call them again for each use.
 *
 * Numbers: GlobalsAuto (auto-only: timeouts, ramp timing, turret + velocity per shoot pose)
 *          GlobalsTele (shared with TeleOp: FEED_DELAY_S, CLEAR_S, SHOT_MAX_S, powers, servo positions).
 */
public class AutoSequences {

    // ==================== INIT ====================

    /** Safe state, sent straight away (used in INIT): intake + feeder OFF, deploy UP, ramp UP, feedLock BLOCK, shooter OFF, hood INIT. */
    public static void initNow(IntakeSS intake, ShooterSS shooter) {
        intake.updateState(IntakeSS.INTAKE.OFF);
        intake.updateState(IntakeSS.FEEDER.OFF);
        intake.updateState(IntakeSS.DEPLOY.UP);
        intake.updateState(IntakeSS.FLOWER.UP);
        intake.updateState(IntakeSS.FEEDLOCK.BLOCK);
        shooter.updateState(ShooterSS.SHOOTER.OFF);
        shooter.updateState(ShooterSS.HOOD.INIT);
    }

    // ==================== TURRET + SHOOTER ====================

    /** Both turret servos to a fixed position (no tracking), kept inside TURRET_SERVO_MIN / MAX. */
    public static void turretNow(RobotHardware robot, double pos) {
        pos = Range.clip(pos, TURRET_SERVO_MIN, TURRET_SERVO_MAX);
        robot.turret1.setPosition(pos);
        robot.turret2.setPosition(pos);
    }

    public static Command turret(RobotHardware robot, DoubleSupplier pos) {
        return new InstantCommand(() -> turretNow(robot, pos.getAsDouble()));
    }

    /** Shooter ON at this velocity (ticks/s), hood UP. */
    public static Command spinUp(ShooterSS shooter, DoubleSupplier velocity) {
        return new InstantCommand(() -> {
            shooter.onVelocity = velocity.getAsDouble();
            shooter.updateState(ShooterSS.SHOOTER.ON);
            shooter.updateState(ShooterSS.HOOD.UP);
        });
    }

    /** Turret to the shoot pose value + shooter to its velocity (send while driving to that pose). */
    public static Command aimAt(RobotHardware robot, ShooterSS shooter, DoubleSupplier turretPos, DoubleSupplier velocity) {
        return new ParallelCommandGroup(turret(robot, turretPos), spinUp(shooter, velocity));
    }

    /** Waits until the shooter is ready (SHOOTER_READY_TOL), at most AUTO_SPINUP_TIMEOUT_S. */
    public static Command waitForSpeed(ShooterSS shooter) {
        return new WaitForSensorCommand(shooter::isReadyToShoot, ms(AUTO_SPINUP_TIMEOUT_S));
    }

    /**
     * Shoot everything (same steps as TeleOpV1's SHOOTING):
     * feedLock PASS, after FEED_DELAY_S intake + feeder SLOW, until all 5 beams are clear for CLEAR_S
     * (at most SHOT_MAX_S), wait AUTO_SHOOT_EXTRA_S, intake + feeder OFF, feedLock BLOCK. Shooter stays ON.
     */
    public static Command shootAll(RobotHardware robot, IntakeSS intake) {
        return new SequentialCommandGroup(
                intake.feedLockCommand(IntakeSS.FEEDLOCK.PASS),
                new WaitCommand(ms(FEED_DELAY_S)),
                intake.intakeCommand(IntakeSS.INTAKE.SLOW),
                intake.feederCommand(IntakeSS.FEEDER.SLOW),
                new WaitForSensorCommand(robot::isEmpty, ms(SHOT_MAX_S), ms(CLEAR_S)),
                new WaitCommand(ms(AUTO_SHOOT_EXTRA_S)),
                intake.intakeCommand(IntakeSS.INTAKE.OFF),
                intake.feederCommand(IntakeSS.FEEDER.OFF),
                intake.feedLockCommand(IntakeSS.FEEDLOCK.BLOCK)
        );
    }

    public static Command speedThenShoot(RobotHardware robot, IntakeSS intake, ShooterSS shooter) {
        return new SequentialCommandGroup(waitForSpeed(shooter), shootAll(robot, intake));
    }

    // ==================== INTAKE ====================

    /** Ground intake on a path (garden, alliance preload): feedLock BLOCK, deploy DOWN, drive + intake until full / timeout, deploy UP. */
    public static Command groundIntake(RobotHardware robot, IntakeSS intake, Follower follower,
                                       Path path, double pathTimeoutS, double intakeTimeoutS) {
        return new SequentialCommandGroup(
                intake.feedLockCommand(IntakeSS.FEEDLOCK.BLOCK),
                intake.deployCommand(IntakeSS.DEPLOY.DOWN),
                new ParallelCommandGroup(
                        new PathCommand(follower, path, pathTimeoutS),
                        new IntakeUntilFullCommand(robot, intake, follower, intakeTimeoutS)),
                intake.deployCommand(IntakeSS.DEPLOY.UP)
        );
    }

    /** Same as groundIntake, but the path runs at speed (0..1 of max path speed, e.g. 0.6). */
    public static Command groundIntakeWithSpeed(RobotHardware robot, IntakeSS intake, Follower follower,
                                       Path path, double pathTimeoutS, double intakeTimeoutS, double speed) {
        return new SequentialCommandGroup(
                intake.feedLockCommand(IntakeSS.FEEDLOCK.BLOCK),
                intake.deployCommand(IntakeSS.DEPLOY.DOWN),
                new ParallelCommandGroup(
                        new PathCommand(follower, path, pathTimeoutS, speed),
                        new IntakeUntilFullCommand(robot, intake, follower, intakeTimeoutS)),
                intake.deployCommand(IntakeSS.DEPLOY.UP)
        );
    }

    /** Flower intake standing still (the shoot pose is also the flower spot): ramp DOWN + deploy MID, until full / timeout, deploy UP. Ramp stays DOWN. */
    public static Command flowerIntakeHere(RobotHardware robot, IntakeSS intake, double intakeTimeoutS) {
        return new SequentialCommandGroup(
                intake.feedLockCommand(IntakeSS.FEEDLOCK.BLOCK),
                rampDownDeployMid(intake),
                new IntakeUntilFullCommand(robot, intake, () -> true, intakeTimeoutS),   // timeout counts from now
                intake.deployCommand(IntakeSS.DEPLOY.UP)
        );
    }

    // ==================== FLOWER RAMP ====================

    public static Command rampDownDeployMid(IntakeSS intake) {
        return new ParallelCommandGroup(
                intake.flowerCommand(IntakeSS.FLOWER.DOWN),
                intake.deployCommand(IntakeSS.DEPLOY.MID));
    }

    public static Command rampUp(IntakeSS intake) {
        return intake.flowerCommand(IntakeSS.FLOWER.UP);
    }

    /**
     * Runs action part-way along the path the follower starts NOW (put it in the same ParallelCommandGroup
     * as that path's PathCommand): at path fraction frac (bySeconds = false) or secs after the path starts
     * (bySeconds = true) - or when the path ends, whichever comes first.
     */
    public static Command onPath(Follower follower, boolean bySeconds, double frac, double secs, Command action) {
        return new SequentialCommandGroup(
                new ParallelRaceGroup(
                        bySeconds ? new AtPathSeconds(secs) : new AtPathFraction(follower, frac),
                        new WaitUntilCommand(() -> !follower.following())),
                action);
    }

    // ==================== END ====================

    /** Everything off except the flower ramp (it may still have to come up on the park path): intake, feeder, shooter OFF, deploy UP, feedLock BLOCK. */
    public static Command stopAllButRamp(IntakeSS intake, ShooterSS shooter) {
        return new ParallelCommandGroup(
                intake.intakeCommand(IntakeSS.INTAKE.OFF),
                intake.feederCommand(IntakeSS.FEEDER.OFF),
                intake.deployCommand(IntakeSS.DEPLOY.UP),
                intake.feedLockCommand(IntakeSS.FEEDLOCK.BLOCK),
                shooter.shooterCommand(ShooterSS.SHOOTER.OFF));
    }

    private static long ms(double seconds) {
        return Math.round(seconds * 1000);
    }
}
