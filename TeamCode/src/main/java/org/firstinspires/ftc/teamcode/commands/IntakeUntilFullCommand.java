package org.firstinspires.ftc.teamcode.commands;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.ALL_BROKEN_S;

import com.arcrobotics.ftclib.command.CommandBase;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.newsubsystems.IntakeSS;
import org.firstinspires.ftc.teamcode.newsubsystems.IntakeSS.FEEDER;
import org.firstinspires.ftc.teamcode.newsubsystems.IntakeSS.INTAKE;

import java.util.function.BooleanSupplier;

/*
 * Auto intake (V2 beams: b1, b2 intake / b3, b4 feeder / b5 feedLock):
 *   intake ON, feeder ON - but feeder OFF while b4 AND b5 are broken (pollen waits at the feedLock)
 *   b1 && b2 && b3 && (b4 || b5) broken for ALL_BROKEN_S = FULL (4 pollen, same rule as TeleOpV1/V2)
 *     -> intake + feeder OFF, command ends
 *
 * Timeout counts from ARRIVING, not from the start:
 *   new IntakeUntilFullCommand(robot, intakeSS, follower, 4.0)      <- next to a PathCommand in a ParallelCommandGroup
 *   -> keeps intaking while driving, then at most 4 s after the path has ended
 *      ("arrived" = the follower is no longer FOLLOWing a path: it switched to HOLD at the end / timeout)
 *   new IntakeUntilFullCommand(robot, intakeSS, pathCmd::done, 4.0) <- same, with a PathCommand variable
 * The feedLock is NOT touched here (BLOCK it before, so pollen can't go straight into the shooter).
 */
public class IntakeUntilFullCommand extends CommandBase {

    private final RobotHardware robot;
    private final IntakeSS intakeSS;
    private final BooleanSupplier arrived;
    private final double afterArriveS;

    private final ElapsedTime allBrokenTimer = new ElapsedTime();
    private final ElapsedTime arriveTimer = new ElapsedTime();
    private boolean allBrokenSeen = false;
    private boolean arrivedSeen = false;
    private boolean full = false;
    private int loops = 0;   // arrival is only checked from the 2nd loop (the path must have started first)

    public IntakeUntilFullCommand(RobotHardware robot, IntakeSS intakeSS,
                                  BooleanSupplier arrived, double afterArriveS) {
        this.robot = robot;
        this.intakeSS = intakeSS;
        this.arrived = arrived;
        this.afterArriveS = afterArriveS;
    }

    /** "Arrived" = the follower has stopped following a path (the PathCommand next to this one ended). */
    public IntakeUntilFullCommand(RobotHardware robot, IntakeSS intakeSS,
                                  Follower follower, double afterArriveS) {
        this(robot, intakeSS, () -> !follower.following(), afterArriveS);
    }

    @Override
    public void initialize() {
        allBrokenSeen = false;
        arrivedSeen = false;
        full = false;
        loops = 0;
        intakeSS.updateState(INTAKE.ON);
        intakeSS.updateState(FEEDER.ON);
    }

    @Override
    public void execute() {
        boolean b4 = RobotHardware.blocked(robot.b4_feeder);
        boolean b5 = RobotHardware.blocked(robot.b5_feedlock);
        boolean all = RobotHardware.blocked(robot.b1_intake)
                && RobotHardware.blocked(robot.b2_intake)
                && RobotHardware.blocked(robot.b3_feeder)
                && (b4 || b5);

        // FULL: b1 && b2 && b3 && (b4 || b5) broken for ALL_BROKEN_S (4 pollen, same as TeleOp)
        if (all) {
            if (!allBrokenSeen) {
                allBrokenSeen = true;
                allBrokenTimer.reset();
            } else if (allBrokenTimer.seconds() >= ALL_BROKEN_S) {
                full = true;
            }
        } else {
            allBrokenSeen = false;
        }

        // feeder rule (only write when it changes)
        FEEDER want = (b4 && b5) ? FEEDER.OFF : FEEDER.ON;
        if (intakeSS.feeder != want) intakeSS.updateState(want);

        // arrival -> start the timeout
        loops++;
        if (!arrivedSeen && loops >= 2 && arrived.getAsBoolean()) {
            arrivedSeen = true;
            arriveTimer.reset();
        }
    }

    @Override
    public boolean isFinished() {
        return full || (arrivedSeen && arriveTimer.seconds() >= afterArriveS);
    }

    @Override
    public void end(boolean interrupted) {
        intakeSS.updateState(INTAKE.OFF);
        intakeSS.updateState(FEEDER.OFF);
    }

    /** True when it ended because it was FULL (b1 && b2 && b3 && (b4 || b5)), not by timeout (for telemetry). */
    public boolean wasFull() {
        return full;
    }
}
