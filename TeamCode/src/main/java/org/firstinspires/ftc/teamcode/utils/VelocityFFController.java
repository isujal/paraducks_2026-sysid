package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/*
 * Flywheel velocity controller that drives the motors with setVelocity(),
 * so the REV hub's own velocity PIDF loop does the closed-loop work, and adds
 * kS + kV + kA feedforward, a setpoint ramp, voltage compensation and boost on top.
 *
 * HOW THE HUB LOOP WORKS (RUN_USING_ENCODER + setVelocity):
 *
 *   hubOutput = F*cmd + P*(cmd - vel) + I*sum(cmd - vel) + D*d(cmd - vel)
 *
 *   on a scale where 32767 = full power, with cmd and vel in ticks/s.
 *   (This is why the usual guide says F = 32767 / maxTicksPerSecond.)
 *
 * WHERE kS / kV / kA GO:
 *
 *   kV  (power per ticks/s) -> sent to the hub as F = kV * 32767 * (nominalV / batteryV)
 *       So F is the kV feedforward, rescaled for battery voltage.
 *   kS  (power) and kA (power per ticks/s^2) cannot be put inside the hub loop,
 *       so they are added to the velocity command as a "lead":
 *
 *         cmd = ref + (kS*sign(ref) + kA*refAccel) / kV
 *
 *       F*cmd then contains exactly kS + kV*ref + kA*refAccel (voltage compensated).
 *       This is exact when hub P = I = 0. With P/I on, the lead is also seen as error
 *       and pushes a bit harder than intended; I will clean up any steady offset,
 *       so with I > 0 you can usually leave kS = 0.
 *
 * SETPOINT RAMP (maxAccel): ref moves toward the target at maxAccel ticks/s^2, so
 * refAccel = maxAccel while ramping and kA adds the spin-up push. maxAccel <= 0 means
 * no ramp: ref = target and the kA term is 0.
 *
 * BOOST: when the wheel falls more than boostEnter below ref (a ball just went
 * through), boostOffset ticks/s is added to the command until the error drops
 * under boostExit, so the hub drives near full power to recover. Hysteresis stops
 * it chattering.
 *
 * Usage, with live tuning from FTC Dashboard:
 *
 *   @Config
 *   public class GlobalsTele {
 *       public static VelocityFFController.Gains SHOOTER = new VelocityFFController.Gains();
 *   }
 *
 *   VelocityFFController shooterCtrl = new VelocityFFController(GlobalsTele.SHOOTER);
 *   // every loop:
 *   shooterCtrl.update(targetTps, robot.shooter1.getVelocity(), robot.voltage,
 *                      robot.shooter1, robot.shooter2);
 *
 * Motors must be in RUN_USING_ENCODER and each motor needs its own encoder plugged
 * in, because setVelocity() makes each hub port run its own loop on its own encoder.
 */
public class VelocityFFController {

    /** Full-scale hub output used by the velocity PIDF loop. */
    public static final double HUB_FULL_SCALE = 32767.0;

    /** All tunables. Public non-final fields so FTC Dashboard can edit them live. */
    public static class Gains {
        // Feedforward (in power units, same meaning as a setPower() controller)
        public double kS = 0;          // power to overcome friction
        public double kV = 0;          // power per ticks/s
        public double kA = 0;          // power per ticks/s^2

        // Hub feedback (same numbers you would pass to setVelocityPIDFCoefficients)
        public double hubP = 0;
        public double hubI = 0;
        public double hubD = 0;

        /** Setpoint ramp rate in ticks/s^2. <= 0 disables the ramp (and kA). */
        public double maxAccel = 0;

        public boolean boostEnabled = false;
        /** Start boosting when error (ticks/s) goes above this. */
        public double boostEnter = 150;
        /** Stop boosting when error (ticks/s) drops below this. */
        public double boostExit = 50;
        /** ticks/s added to the command while boosting. */
        public double boostOffset = 1000;

        /** Voltage kV was tuned at. <= 0 disables voltage compensation. */
        public double nominalVoltage = 12.0;

        /** Only re-send PIDF to the hub when F changes by more than this fraction (bus writes cost loop time). */
        public double fResendTolerance = 0.01;
    }

    public Gains gains;

    // Read-only after update(): for telemetry / graphs
    public double ref, refAccel, error, command, hubF;
    public double ksLead, kaLead, boostLead;
    public boolean boosting = false;

    private final ElapsedTime timer = new ElapsedTime();
    private boolean first = true;

    // Last PIDF actually sent to the hub
    private double sentP = Double.NaN, sentI = Double.NaN, sentD = Double.NaN, sentF = Double.NaN;

    public VelocityFFController(Gains gains) {
        this.gains = gains;
    }

    /** Call when the shooter is switched off / mode changes. */
    public void reset() {
        first = true;
        boosting = false;
        ref = refAccel = error = command = 0;
        ksLead = kaLead = boostLead = 0;
        timer.reset();
    }

    /** Forces the next update() to re-send PIDF to the hub (e.g. after init()). */
    public void invalidatePIDF() {
        sentP = sentI = sentD = sentF = Double.NaN;
    }

    /**
     * Computes the velocity command and the hub F value. Does not touch any motor.
     *
     * @param target   ticks/s (<= 0 = off)
     * @param measured ticks/s from getVelocity()
     * @param voltage  battery voltage (e.g. robot.voltage)
     * @return velocity command in ticks/s to pass to setVelocity()
     */
    public double calculate(double target, double measured, double voltage) {
        Gains g = gains;
        double dt = timer.seconds();
        timer.reset();

        double voltageScale = (g.nominalVoltage > 0 && voltage > 1) ? g.nominalVoltage / voltage : 1;
        hubF = Math.max(g.kV, 0) * HUB_FULL_SCALE * voltageScale;

        if (target <= 0) {
            reset();
            return 0;
        }

        // On the first loop after reset, start the ramp from the current speed
        if (first) ref = Math.max(measured, 0);

        // Setpoint ramp -> reference + its acceleration
        double prevRef = ref;
        if (g.maxAccel > 0 && !first && dt > 1e-4) {
            double maxStep = g.maxAccel * dt;
            ref += Range.clip(target - ref, -maxStep, maxStep);
            refAccel = (ref - prevRef) / dt;
        } else {
            ref = target;
            refAccel = 0;
        }
        first = false;

        error = ref - measured;

        // kS / kA as a velocity lead (only possible when kV > 0)
        if (g.kV > 1e-9) {
            ksLead = g.kS * Math.signum(ref) / g.kV;
            kaLead = g.kA * refAccel / g.kV;
        } else {
            ksLead = kaLead = 0;
        }

        // Boost with hysteresis
        if (g.boostEnabled) {
            if (error > g.boostEnter) boosting = true;
            else if (error < g.boostExit) boosting = false;
        } else {
            boosting = false;
        }
        boostLead = boosting ? g.boostOffset : 0;

        command = Math.max(ref + ksLead + kaLead + boostLead, 0);
        return command;
    }

    /**
     * calculate() + sends PIDF (only when changed) + setVelocity() on every motor given.
     *
     * @return velocity command sent, ticks/s
     */
    public double update(double target, double measured, double voltage, DcMotorEx... motors) {
        double cmd = calculate(target, measured, voltage);
        Gains g = gains;

        boolean pidChanged = g.hubP != sentP || g.hubI != sentI || g.hubD != sentD
                || Double.isNaN(sentF)
                || Math.abs(hubF - sentF) > Math.abs(sentF) * g.fResendTolerance;

        for (DcMotorEx m : motors) {
            if (m.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
                m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            }
            if (pidChanged) m.setVelocityPIDFCoefficients(g.hubP, g.hubI, g.hubD, hubF);
            m.setVelocity(cmd);
        }
        if (pidChanged) {
            sentP = g.hubP;
            sentI = g.hubI;
            sentD = g.hubD;
            sentF = hubF;
        }
        return cmd;
    }

    /** True when the wheel is at the target (ramp finished and error within tolerance). */
    public boolean atTarget(double target, double tolerance) {
        return target > 0 && Math.abs(ref - target) < 1e-6 && Math.abs(error) <= tolerance;
    }
}
