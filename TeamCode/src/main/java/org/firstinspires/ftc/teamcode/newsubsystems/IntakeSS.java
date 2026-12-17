package org.firstinspires.ftc.teamcode.newsubsystems;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.*;

import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.logging.RobotLogger;

/*
 * Intake + feeder motors, intakeDeploy, flowerRamp and feedLock servos.
 * (Mix of GitHub BioBuzz intake_subsystem and Sankalp Quickstart IntakeSubsystem.)
 *
 * Powers / positions are sent ONLY when updateState() is called (no periodic()),
 * so a Dashboard edit of a power takes effect at the next state change.
 *
 * Positive power = pollen IN for both motors. If a motor spins the wrong way,
 * flip its direction in RobotHardware, not here.
 *
 * Numbers: GlobalsTele (INTAKE_POWER, FEEDER_POWER, *_POWER_SLOW, REVERSE_POWER,
 * INTAKEDEPLOY_*, FLOWERRAMP_*, FEEDLOCK_*).
 */
public class IntakeSS extends SubsystemBase {
    private final RobotHardware robot;
    public IntakeSS(RobotHardware robot) {
        this.robot = robot;
        RobotLogger.watch(this);   // state in the always-on log
    }

    public enum INTAKE { OFF, ON, SLOW, REVERSE }
    public enum FEEDER { OFF, ON, SLOW, REVERSE }
    public enum DEPLOY { UP, DOWN ,MID}
    public enum FLOWER { UP, DOWN ,MID}
    public enum FEEDLOCK { BLOCK, PASS }

    // current states (null = never sent)
    public INTAKE intake = INTAKE.OFF;
    public FEEDER feeder = FEEDER.OFF;
    public DEPLOY deploy = DEPLOY.UP;
    public FLOWER flower = FLOWER.UP;
    public FEEDLOCK feedLock = FEEDLOCK.BLOCK;

    // last sent powers, for telemetry
    public double intakePower = 0, feederPower = 0;

    // last sent servo positions (NaN = this servo was never sent, so periodic() leaves it alone)
    private double sentDeploy = Double.NaN, sentFlower = Double.NaN, sentFeedLock = Double.NaN;



    // ==================== STATES ====================

    public void updateState(INTAKE state) {
        intake = state;
        intakePower = powerFor(state);
        robot.intake.setPower(intakePower);
    }

    public void updateState(FEEDER state) {
        feeder = state;
        feederPower = powerFor(state);
        robot.feeder.setPower(feederPower);
    }

    public void updateState(DEPLOY state) {
        deploy = state;
        sentDeploy = posFor(state);
        robot.intakeDeploy.setPosition(sentDeploy);
    }

    public void updateState(FLOWER state) {
        flower = state;
        sentFlower = posFor(state);
        robot.flowerRamp.setPosition(sentFlower);
    }

    public void updateState(FEEDLOCK state) {
        feedLock = state;
        sentFeedLock = posFor(state);
        robot.feedLock.setPosition(sentFeedLock);
    }

    // ----- values of each state, read LIVE from GlobalsTele -----
    private static double powerFor(INTAKE s) {
        switch (s) {
            case ON:      return INTAKE_POWER;
            case SLOW:    return INTAKE_POWER_SLOW;
            case REVERSE: return -REVERSE_POWER;
            default:      return 0;
        }
    }
    private static double powerFor(FEEDER s) {
        switch (s) {
            case ON:      return FEEDER_POWER;
            case SLOW:    return FEEDER_POWER_SLOW;
            case REVERSE: return -REVERSE_POWER;
            default:      return 0;
        }
    }
    private static double posFor(DEPLOY s) {
        switch (s) {
            case DOWN: return INTAKEDEPLOY_DOWN;
            case MID:  return INTAKEDEPLOY_MID;
            default:   return INTAKEDEPLOY_UP;
        }
    }
    private static double posFor(FLOWER s) {
        switch (s) {
            case DOWN: return FLOWERRAMP_DOWN;
            case MID:  return FLOWERRAMP_MID;
            default:   return FLOWERRAMP_UP;
        }
    }

    private static double posFor(FEEDLOCK s) { return s == FEEDLOCK.PASS ? FEEDLOCK_PASS : FEEDLOCK_BLOCK; }

    // ==================== EVERY LOOP ====================

    /**
     * Dashboard edits of GlobalsTele powers / positions apply LIVE: the current state's value is
     * re-sent only when it differs from what was last sent (no hub write otherwise).
     */
    @Override
    public void periodic() {
        double ip = powerFor(intake);
        if (ip != intakePower) { intakePower = ip; robot.intake.setPower(ip); }
        double fp = powerFor(feeder);
        if (fp != feederPower) { feederPower = fp; robot.feeder.setPower(fp); }

        double p;
        if (!Double.isNaN(sentDeploy) && (p = posFor(deploy)) != sentDeploy) { sentDeploy = p; robot.intakeDeploy.setPosition(p); }
        if (!Double.isNaN(sentFlower) && (p = posFor(flower)) != sentFlower) { sentFlower = p; robot.flowerRamp.setPosition(p); }
        if (!Double.isNaN(sentFeedLock) && (p = posFor(feedLock)) != sentFeedLock) { sentFeedLock = p; robot.feedLock.setPosition(p); }
    }

    /** Intake + feeder off (servos stay where they are). */
    public void stop() {
        updateState(INTAKE.OFF);
        updateState(FEEDER.OFF);
    }

    // ==================== COMMANDS ====================

    public InstantCommand intakeCommand(INTAKE state)     { return new InstantCommand(() -> updateState(state)); }
    public InstantCommand feederCommand(FEEDER state)     { return new InstantCommand(() -> updateState(state)); }
    public InstantCommand deployCommand(DEPLOY state)     { return new InstantCommand(() -> updateState(state)); }
    public InstantCommand flowerCommand(FLOWER state)     { return new InstantCommand(() -> updateState(state)); }
    public InstantCommand feedLockCommand(FEEDLOCK state) { return new InstantCommand(() -> updateState(state)); }
    public InstantCommand stopCommand()                   { return new InstantCommand(this::stop); }
}
