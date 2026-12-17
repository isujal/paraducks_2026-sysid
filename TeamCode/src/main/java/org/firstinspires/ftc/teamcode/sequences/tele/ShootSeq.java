package org.firstinspires.ftc.teamcode.sequences.tele;

import com.arcrobotics.ftclib.command.Command;

import org.firstinspires.ftc.teamcode.newsubsystems.IntakeSS;

/*
 * Shot SERVO steps of the TeleOp cycle.
 * Feeding (intake + feeder SLOW after FEED_DELAY_S) is done by the TeleOp state machine.
 */
public class ShootSeq {

    /** Shot starts: flap open, pollen can go into the shooter. */
    public static Command shotStart(IntakeSS intake) {
        return intake.feedLockCommand(IntakeSS.FEEDLOCK.PASS);
    }

    /** Shot over / stopped: flap closed. */
    public static Command shotEnd(IntakeSS intake) {
        return intake.feedLockCommand(IntakeSS.FEEDLOCK.BLOCK);
    }
}
