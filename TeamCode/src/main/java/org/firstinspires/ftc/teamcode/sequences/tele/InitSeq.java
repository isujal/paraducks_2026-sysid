package org.firstinspires.ftc.teamcode.sequences.tele;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;

import org.firstinspires.ftc.teamcode.newsubsystems.IntakeSS;
import org.firstinspires.ftc.teamcode.newsubsystems.ShooterSS;
import org.firstinspires.ftc.teamcode.newsubsystems.TurretSS;

/*
 * Everything to a known, safe state (TeleOp BACK, and at START if BACK was skipped in init):
 *   intake OFF, feeder OFF, intakeDeploy UP, flowerRamp UP, feedLock BLOCK,
 *   shooter OFF, hood INIT, turret BACK (TURRET_BACK = 0.5, no tracking).
 */
public class InitSeq {

    public static Command initSeq(IntakeSS intake, ShooterSS shooter, TurretSS turret) {
        return new ParallelCommandGroup(
                intake.intakeCommand(IntakeSS.INTAKE.OFF),
                intake.feederCommand(IntakeSS.FEEDER.OFF),
                intake.deployCommand(IntakeSS.DEPLOY.UP),
                intake.flowerCommand(IntakeSS.FLOWER.UP),
                intake.feedLockCommand(IntakeSS.FEEDLOCK.BLOCK),
                shooter.shooterCommand(ShooterSS.SHOOTER.OFF),
                shooter.hoodCommand(ShooterSS.HOOD.INIT),
                turret.backCommand()
        );
    }
}
