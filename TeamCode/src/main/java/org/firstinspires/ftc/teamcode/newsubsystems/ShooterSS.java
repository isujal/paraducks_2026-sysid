package org.firstinspires.ftc.teamcode.newsubsystems;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.*;

import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.logging.RobotLogger;

/*
 * Flywheel (shooter1 + shooter2, one wheel) and hood.
 * (Based on GitHub BioBuzz shoot_subsystem.)
 *
 * FLYWHEEL: the REV hub's own velocity PIDF. Both motors get the SAME target and the
 * SAME coefficients (Internal_kP/I/D/F), so the two hub loops never fight.
 *   OFF  -> 0
 *   IDLE -> SHOOTER_SLOW_VEL  (running, not shooting)
 *   ON   -> SHOOTER_VELOCITY
 * setVelocity() is sent by updateState(), and again by periodic() when the preset for the current
 * state (SHOOTER_VELOCITY / SHOOTER_SLOW_VEL) was changed on Dashboard.
 *
 * VOLTAGE COMP: periodic() -> updatePIDF() re-sends the coefficients with
 *   F = Internal_kF * NOMINAL_VOLTAGE / battery
 * whenever the battery moved more than SHOOTER_VOLTAGE_STEP, or a k value was changed
 * (Dashboard). Battery = robot.voltage, so call robot.update() every loop.
 *
 * Needs: both shooters RUN_USING_ENCODER (RobotHardware does this), both encoders
 * plugged in, and each encoder counting POSITIVE when its motor spins forward
 * (otherwise the hub loop runs away).
 */
public class ShooterSS extends SubsystemBase {

    public enum SHOOTER { OFF, IDLE, ON }
    public enum HOOD { INIT, UP }

    public SHOOTER shooter = SHOOTER.OFF;
    public HOOD hood = null;   // null = never sent

    // telemetry
    public double target = 0, velocity = 0, v1 = 0, v2 = 0, sentF = 0;
    /** PIDF read BACK from the hub after the last send (proof it arrived). null = not sent yet. */
    public PIDFCoefficients hubPIDF1 = null, hubPIDF2 = null;
    public int pidfSends = 0;

    /** Autos: velocity for ON (ticks/s) instead of SHOOTER_VELOCITY. NaN = SHOOTER_VELOCITY (TeleOp never sets it). */
    public double onVelocity = Double.NaN;

    private final RobotHardware robot;

    // last coefficients / voltage sent to the hubs
    private double lastVoltage = Double.NaN;
    private double lastP = Double.NaN, lastI, lastD, lastF;
    private double sentHood = Double.NaN;   // last hood position sent (NaN = never)

    public ShooterSS(RobotHardware robot) {
        this.robot = robot;
        RobotLogger.watch(this);   // state in the always-on log
    }

    // ==================== STATES ====================

    public void updateState(SHOOTER state) {
        shooter = state;
        target = presetFor(state);
        robot.shooter1.setVelocity(target);
        robot.shooter2.setVelocity(target);
    }

    /** Target velocity of a state, read live from GlobalsTele (ON: onVelocity when an auto set it). */
    private double presetFor(SHOOTER state) {
        switch (state) {
            case ON:   return Double.isNaN(onVelocity) ? SHOOTER_VELOCITY : onVelocity;
            case IDLE: return SHOOTER_SLOW_VEL;
            default:   return 0;
        }
    }

    public void updateState(HOOD state) {
        hood = state;
        sentHood = hoodPos(state);
        robot.hood.setPosition(sentHood);
    }

    /** Hood position of a state, read live from GlobalsTele (incl. HOOD_TRIM). */
    private static double hoodPos(HOOD state) {
        return Range.clip((state == HOOD.UP ? HOOD_UP : HOOD_INIT) + HOOD_TRIM, 0, 1);
    }

    /** On and within buffer ticks/s of the target (average of both encoders). */
    public boolean isReadyToShoot(double buffer) {
        return shooter == SHOOTER.ON && Math.abs(target - velocity) <= buffer;
    }

    public boolean isReadyToShoot() {
        return isReadyToShoot(SHOOTER_READY_TOL);
    }

    public void stop() {
        updateState(SHOOTER.OFF);
    }

    // ==================== EVERY LOOP ====================

    @Override
    public void periodic() {
        v1 = robot.shooter1.getVelocity();
        v2 = robot.shooter2.getVelocity();
        velocity = (v1 + v2) / 2;

        // Dashboard edit of SHOOTER_VELOCITY / SHOOTER_SLOW_VEL: re-send, only when it changed
        double want = presetFor(shooter);
        if (shooter != SHOOTER.OFF && want != target) {
            target = want;
            robot.shooter1.setVelocity(target);
            robot.shooter2.setVelocity(target);
        }
        // Dashboard edit of HOOD_UP / HOOD_INIT / HOOD_TRIM: re-send, only when it changed
        if (hood != null) {
            double h = hoodPos(hood);
            if (h != sentHood) { sentHood = h; robot.hood.setPosition(h); }
        }
        updatePIDF();
    }

    /** Sends the hub PIDF (voltage-compensated F) only when the battery or a k value changed. */
    public void updatePIDF() {
        double voltage = robot.voltage;
        boolean gainsChanged = Internal_kP != lastP || Internal_kI != lastI
                || Internal_kD != lastD || Internal_kF != lastF;
        boolean voltageMoved = Double.isNaN(lastVoltage) || Math.abs(voltage - lastVoltage) > SHOOTER_VOLTAGE_STEP;
        if (!gainsChanged && !voltageMoved) return;

        double f = (SHOOTER_VOLTAGE_COMP && voltage > 1) ? Internal_kF * NOMINAL_VOLTAGE / voltage : Internal_kF;
        robot.shooter1.setVelocityPIDFCoefficients(Internal_kP, Internal_kI, Internal_kD, f);
        robot.shooter2.setVelocityPIDFCoefficients(Internal_kP, Internal_kI, Internal_kD, f);
        // read back once per send (a hub read, only here - not every loop)
        hubPIDF1 = robot.shooter1.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        hubPIDF2 = robot.shooter2.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        pidfSends++;

        sentF = f;
        lastVoltage = voltage;
        lastP = Internal_kP;
        lastI = Internal_kI;
        lastD = Internal_kD;
        lastF = Internal_kF;
    }

    // ==================== COMMANDS ====================

    public InstantCommand shooterCommand(SHOOTER state) { return new InstantCommand(() -> updateState(state)); }
    public InstantCommand hoodCommand(HOOD state)       { return new InstantCommand(() -> updateState(state)); }
}
