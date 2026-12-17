package org.firstinspires.ftc.teamcode.sysid;

/*
 * One mechanism to characterise. Describe each mechanism once in SysIdRobotConfig:
 *
 *   SysIdMechanism.flywheel("shooter")
 *       .motors("shooter1", "shooter2")
 *       .reversed(false, false)
 *       .encoders("shooter1", "shooter2")
 *
 * Types:
 *   FLYWHEEL  spins freely (shooter, roller). Forward tests only by default; coast-down is logged.
 *   ELEVATOR  linear lift against gravity. Fits kG (constant). Needs soft limits.
 *   ARM       pivoting arm. Fits kCos. Units must be degrees, armZeroDeg = angle at encoder 0.
 *   SIMPLE    anything else with no gravity term (turntable, horizontal slide).
 *
 * Units: positions are logged as ticks / ticksPerUnit. Leave units("ticks", 1) to log raw ticks.
 */
public class SysIdMechanism {

    public enum Type { FLYWHEEL, ELEVATOR, ARM, SIMPLE }

    public final String name;
    public final Type type;

    String[] motorNames = new String[0];
    boolean[] reversed = new boolean[0];
    String[] encoderNames = new String[0];
    boolean[] encoderReversed = new boolean[0];
    String unit = "ticks";
    double ticksPerUnit = 1.0;
    double minPosition = Double.NEGATIVE_INFINITY;
    double maxPosition = Double.POSITIVE_INFINITY;
    double armZeroDeg = 0.0;
    double maxVolts = 12.0;
    boolean allowReverse = true;

    private SysIdMechanism(String name, Type type) {
        this.name = name;
        this.type = type;
    }

    public static SysIdMechanism flywheel(String name) {
        SysIdMechanism m = new SysIdMechanism(name, Type.FLYWHEEL);
        m.allowReverse = false;
        return m;
    }

    public static SysIdMechanism elevator(String name) { return new SysIdMechanism(name, Type.ELEVATOR); }

    public static SysIdMechanism arm(String name) { return new SysIdMechanism(name, Type.ARM); }

    public static SysIdMechanism simple(String name) { return new SysIdMechanism(name, Type.SIMPLE); }

    /** Hardware-map names of every motor that drives this mechanism (all get the same voltage). */
    public SysIdMechanism motors(String... names) {
        motorNames = names;
        reversed = new boolean[names.length];
        return this;
    }

    /** One value per motor, in the same order as motors(). true = Direction.REVERSE. */
    public SysIdMechanism reversed(boolean... values) {
        reversed = values;
        return this;
    }

    /** Motors whose encoders are read; position and velocity are their average. */
    public SysIdMechanism encoders(String... names) {
        encoderNames = names;
        encoderReversed = new boolean[names.length];
        return this;
    }

    /** Flip an encoder's sign if it reads negative while the mechanism moves forward. */
    public SysIdMechanism encodersReversed(boolean... values) {
        encoderReversed = values;
        return this;
    }

    /** e.g. units("in", 384.5 / (Math.PI * 1.5)) for a 1.5 in spool on a 435 rpm motor. */
    public SysIdMechanism units(String unitName, double ticksPerUnitValue) {
        unit = unitName;
        ticksPerUnit = ticksPerUnitValue;
        return this;
    }

    /** Tests stop when position passes these (in units). Required for ELEVATOR and ARM. */
    public SysIdMechanism softLimits(double min, double max) {
        minPosition = min;
        maxPosition = max;
        return this;
    }

    /** ARM only: angle from horizontal (degrees) when the encoder reads 0. */
    public SysIdMechanism armZeroDeg(double degrees) {
        armZeroDeg = degrees;
        return this;
    }

    /** No test ever commands more than this many volts. */
    public SysIdMechanism maxVolts(double volts) {
        maxVolts = volts;
        return this;
    }

    /** FLYWHEEL defaults to forward-only; set true to also allow reverse tests. */
    public SysIdMechanism allowReverse(boolean allow) {
        allowReverse = allow;
        return this;
    }

    /** Returns null if the config is usable, otherwise what is wrong. */
    String problem() {
        if (motorNames.length == 0) return name + ": no motors() given";
        if (reversed.length != motorNames.length) return name + ": reversed() needs one value per motor";
        if (encoderNames.length == 0) return name + ": no encoders() given";
        if (encoderReversed.length != encoderNames.length) return name + ": encodersReversed() needs one value per encoder";
        if (ticksPerUnit <= 0) return name + ": ticksPerUnit must be > 0";
        if ((type == Type.ELEVATOR || type == Type.ARM)
                && (Double.isInfinite(minPosition) || Double.isInfinite(maxPosition))) {
            return name + ": " + type + " needs softLimits()";
        }
        return null;
    }
}
