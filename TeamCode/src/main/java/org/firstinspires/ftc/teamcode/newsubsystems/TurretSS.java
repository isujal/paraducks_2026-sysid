package org.firstinspires.ftc.teamcode.newsubsystems;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.*;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.logging.RobotLogger;

/*
 * TURRET SUBSYSTEM - odometry turret aiming (Sankalp Quickstart TurretSubsystem, ported to ParaducksV2).
 * Both turret servos (turret1, turret2) get the same position. Numbers: GlobalsTele TURRET_*.
 *
 * ANGLES: degrees from the robot FRONT, counter-clockwise + (seen from above):
 *     +90 = robot LEFT   servo TURRET_LEFT_90  (0.1)
 *     180 = robot BACK   servo TURRET_BACK     (0.5)
 *     270 = robot RIGHT  servo TURRET_RIGHT_90 (0.9)
 *   Piecewise linear (own slope each side). Servo 0..1 -> 67.5 .. 292.5 deg with 0.1 / 0.5 / 0.9:
 *   the turret aims around the BACK. A goal in the front dead zone -> nearest limit, atLimit = true.
 *
 * FIELD (Pedro): (0,0) bottom-left, x right, y up, heading CCW+ in radians.
 * GOALS: two hives per alliance (UP = the one with 3 pollen). AUTO = the NEAREST hive. FORCE_UP / FORCE_DOWN.
 *
 * Usage every loop:  turretSS.update(follower.pose());   After follower.setPose(): turretSS.poseWasReset().
 */
public class TurretSS extends SubsystemBase {

    public enum GoalMode { AUTO, FORCE_UP, FORCE_DOWN }
    public enum Hive { UP, DOWN }

    private final RobotHardware robot;

    public boolean tracking = false;
    public GoalMode goalMode = GoalMode.AUTO;
    /** Driver nudge (deg, CCW + = more left), added while tracking. Only update() uses it, NOT the static aim math. */
    public double nudgeDeg = 0;

    // telemetry
    public Hive activeHive = Hive.DOWN;
    public double goalX, goalY;
    public double distance;      // turret pivot -> goal (inches)
    public double wantedDeg;     // turret angle needed, 0..360 (before limits)
    public double commandedDeg;  // turret angle sent (after limits)
    public double servoPos = Double.NaN;
    public boolean atLimit = false;
    public boolean badPose = false;

    private double lastWrite = Double.NaN;
    /** Fixed angle while NOT tracking (deg, CCW from front). NaN = never set, periodic() sends nothing. */
    private double fixedDeg = Double.NaN;
    private double lastHeading = Double.NaN;

    public TurretSS(RobotHardware robot) {
        this.robot = robot;
        RobotLogger.watch(this);   // state in the always-on log
    }

    // ================= main loop =================

    /** Call every loop with follower.pose(). Aims only while tracking is on. */
    public void update(Pose pose) {
        double x = pose.x(), y = pose.y(), h = pose.heading();

        // bad reading guard (NaN or sudden heading jump) -> keep the last turret position
        badPose = Double.isNaN(x) || Double.isNaN(y) || Double.isNaN(h)
                || (!Double.isNaN(lastHeading) && Math.abs(wrapRad(h - lastHeading)) > TURRET_MAX_HEADING_JUMP);
        if (!Double.isNaN(h)) lastHeading = h;
        if (badPose) return;

        selectGoal(x, y);

        distance = distanceToGoal(pose, goalX, goalY);
        wantedDeg = to360(aimDeg(pose, goalX, goalY) + nudgeDeg);
        commandedDeg = clampDeg(wantedDeg);
        atLimit = Math.abs(wrapDeg(commandedDeg - wantedDeg)) > 1e-6;

        if (tracking) write(degToPos(commandedDeg));
    }

    /** Call right after follower.setPose(): a reset is a legal heading jump. */
    public void poseWasReset() {
        lastHeading = Double.NaN;
    }

    private void selectGoal(double robotX, double robotY) {
        switch (goalMode) {
            case FORCE_UP:   activeHive = Hive.UP; break;
            case FORCE_DOWN: activeHive = Hive.DOWN; break;
            default:         activeHive = nearestIsUp(robotX, robotY) ? Hive.UP : Hive.DOWN; break;
        }
        double[] g = hive(activeHive == Hive.UP);
        goalX = g[0];
        goalY = g[1];
    }

    /** The current alliance's UP (true) or DOWN (false) hive, {x, y}. UP = the hive with 3 pollen. */
    public static double[] hive(boolean up) {
        boolean red = RobotHardware.isRed();
        if (up) return red ? new double[]{RED_UP_X, RED_UP_Y} : new double[]{BLUE_UP_X, BLUE_UP_Y};
        return red ? new double[]{RED_DOWN_X, RED_DOWN_Y} : new double[]{BLUE_DOWN_X, BLUE_DOWN_Y};
    }

    /** True when the alliance's UP hive is nearer to (x, y) than its DOWN hive. */
    public static boolean nearestIsUp(double x, double y) {
        double[] up = hive(true), down = hive(false);
        return Math.hypot(up[0] - x, up[1] - y) <= Math.hypot(down[0] - x, down[1] - y);
    }

    // ================= aim math (static: the same numbers in every TeleOp and auto) =================

    /** Turret pivot on the field (inches), from the robot pose and TURRET_OFFSET_FORWARD / _LEFT. */
    public static double[] pivot(Pose pose) {
        double h = pose.heading(), cos = Math.cos(h), sin = Math.sin(h);
        return new double[]{
                pose.x() + TURRET_OFFSET_FORWARD * cos - TURRET_OFFSET_LEFT * sin,
                pose.y() + TURRET_OFFSET_FORWARD * sin + TURRET_OFFSET_LEFT * cos};
    }

    /** Turret angle needed to aim at (goalX, goalY): degrees from the robot front, CCW +, 0..360, before limits. */
    public static double aimDeg(Pose pose, double goalX, double goalY) {
        double[] p = pivot(pose);
        return to360(Math.toDegrees(Math.atan2(goalY - p[1], goalX - p[0]) - pose.heading()) + TURRET_TRIM_DEG);
    }

    /** Turret pivot -> goal distance (inches). */
    public static double distanceToGoal(Pose pose, double goalX, double goalY) {
        double[] p = pivot(pose);
        return Math.hypot(goalX - p[0], goalY - p[1]);
    }

    /** Servo position that aims at (goalX, goalY), clamped to the reachable arc (front dead zone -> nearest limit). */
    public static double aimServoPos(Pose pose, double goalX, double goalY) {
        return Range.clip(degToPos(clampDeg(aimDeg(pose, goalX, goalY))), TURRET_SERVO_MIN, TURRET_SERVO_MAX);
    }

    /** True when (goalX, goalY) is in the front dead zone, so aimServoPos() is only the nearest limit. */
    public static boolean aimAtLimit(Pose pose, double goalX, double goalY) {
        double want = aimDeg(pose, goalX, goalY);
        return Math.abs(wrapDeg(clampDeg(want) - want)) > 1e-6;
    }

    // ================= conversions =================

    /** Turret degrees (0..360, CCW from front) -> servo position, piecewise around the BACK. */
    public static double degToPos(double deg) {
        // NO wrap: deg is a clampDeg() result, can be < 0 (left side past the front) - left formula covers it
        if (deg <= 180) return TURRET_BACK + (180 - deg) / 90.0 * (TURRET_LEFT_90 - TURRET_BACK);
        return TURRET_BACK + (deg - 180) / 90.0 * (TURRET_RIGHT_90 - TURRET_BACK);
    }

    /** Servo position -> turret degrees (0..360). Inverse of degToPos. */
    public static double posToDeg(double pos) {
        boolean leftSide = (TURRET_LEFT_90 - TURRET_BACK) * (pos - TURRET_BACK) >= 0;
        if (leftSide) return 180 - (pos - TURRET_BACK) / (TURRET_LEFT_90 - TURRET_BACK) * 90.0;
        return 180 + (pos - TURRET_BACK) / (TURRET_RIGHT_90 - TURRET_BACK) * 90.0;
    }

    /** The two angles the servo soft limits reach: left-side limit (< 180) and right-side limit (> 180). */
    public static double leftLimitDeg() {
        double a = posToDeg(TURRET_SERVO_MIN), b = posToDeg(TURRET_SERVO_MAX);
        return Math.min(a, b);
    }

    public static double rightLimitDeg() {
        double a = posToDeg(TURRET_SERVO_MIN), b = posToDeg(TURRET_SERVO_MAX);
        return Math.max(a, b);
    }

    /** Keeps the angle inside the reachable arc; a goal in the front dead zone goes to the nearer limit. */
    /**
     * Angle -> the same direction inside the turret's real range [leftLimitDeg, rightLimitDeg].
     * The range can start below 0 (e.g. SERVO_MIN 0.1 = -2 deg, just left of the front), so 358 deg
     * comes back as -2 deg. Outside the range (front dead zone) -> the nearer limit.
     * The result goes straight into degToPos().
     */
    private static double clampDeg(double deg) {
        double lo = leftLimitDeg(), hi = rightLimitDeg();
        for (double d : new double[]{deg, deg - 360, deg + 360}) {
            if (d >= lo && d <= hi) return d;
        }
        // dead zone is around 0 / 360 (the front): pick the limit with the smaller angular distance
        double toLo = Math.abs(wrapDeg(deg - lo)), toHi = Math.abs(wrapDeg(deg - hi));
        return toLo <= toHi ? lo : hi;
    }

    private static double to360(double deg) {
        double d = deg % 360.0;
        return d < 0 ? d + 360.0 : d;
    }

    private static double wrapDeg(double d) {
        d = to360(d);
        return d > 180 ? d - 360 : d;
    }

    private static double wrapRad(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    private void write(double pos) {
        pos = Range.clip(pos, TURRET_SERVO_MIN, TURRET_SERVO_MAX);
        if (!Double.isNaN(lastWrite) && Math.abs(pos - lastWrite) < TURRET_WRITE_TOL) return;
        robot.turret1.setPosition(pos);
        robot.turret2.setPosition(pos);
        lastWrite = pos;
        servoPos = pos;
    }

    // ================= manual =================

    /** Stop tracking and point the turret at an angle (deg, CCW from front). */
    public void setDeg(double deg) {
        tracking = false;
        fixedDeg = deg;
        lastWrite = Double.NaN;
        write(degToPos(clampDeg(to360(deg))));
    }

    /**
     * Fixed turret (not tracking): the servo position of fixedDeg is recomputed every loop from GlobalsTele
     * (TURRET_LEFT_90 / BACK / RIGHT_90, TURRET_SERVO_MIN / MAX), so Dashboard edits apply LIVE.
     * Sent only when the position changed (exact compare - no TURRET_WRITE_TOL, so small edits apply too).
     * While tracking, update(pose) already uses every TURRET_* value live.
     */
    @Override
    public void periodic() {
        if (tracking || Double.isNaN(fixedDeg)) return;
        double pos = Range.clip(degToPos(clampDeg(to360(fixedDeg))), TURRET_SERVO_MIN, TURRET_SERVO_MAX);
        if (pos != lastWrite) {
            robot.turret1.setPosition(pos);
            robot.turret2.setPosition(pos);
            lastWrite = pos;
            servoPos = pos;
            commandedDeg = clampDeg(to360(fixedDeg));
        }
    }

    /** Stop tracking, turret to the back (180 deg = TURRET_BACK). */
    public void toBack() {
        setDeg(180);
    }

    public void setTracking(boolean on) {
        tracking = on;
        lastWrite = Double.NaN;   // force the next write
        if (!on) toBack();
    }

    /** AUTO -> FORCE_UP -> FORCE_DOWN -> AUTO */
    public void cycleGoalMode() {
        goalMode = GoalMode.values()[(goalMode.ordinal() + 1) % GoalMode.values().length];
    }

    // ================= commands =================

    public Command trackCommand(boolean on) {
        return new InstantCommand(() -> setTracking(on));
    }

    public Command backCommand() {
        return new InstantCommand(this::toBack);
    }
}
