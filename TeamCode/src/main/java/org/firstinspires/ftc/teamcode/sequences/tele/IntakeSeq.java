package org.firstinspires.ftc.teamcode.sequences.tele;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;

import org.firstinspires.ftc.teamcode.newsubsystems.IntakeSS;

/*
 * Intake SERVO steps of the TeleOp cycle.
 * Intake / feeder POWERS are not here: TeleOp sets them from the cycle state, only when they change
 * (so a sequence and the state machine never fight over a motor).
 */
public class IntakeSeq {

    /** Start of a cycle: flap closed (pollen waits at the feedLock), intake down. */
    public static Command startCycle(IntakeSS intake) {
        return new ParallelCommandGroup(
                intake.feedLockCommand(IntakeSS.FEEDLOCK.BLOCK),
                intake.deployCommand(IntakeSS.DEPLOY.DOWN)
        );
    }

    /** FULL (or intake stopped with LB): intake up. */
    public static Command intakeUp(IntakeSS intake) {
        return intake.deployCommand(IntakeSS.DEPLOY.UP);
    }

    /** Stop: flap closed, intake up. */
    public static Command stop(IntakeSS intake) {
        return new ParallelCommandGroup(
                intake.feedLockCommand(IntakeSS.FEEDLOCK.BLOCK),
                intake.deployCommand(IntakeSS.DEPLOY.UP)
        );
    }

    /** X held (reverse / flush): flap open. */
    public static Command reverseStart(IntakeSS intake) {
        return intake.feedLockCommand(IntakeSS.FEEDLOCK.PASS);
    }
}
