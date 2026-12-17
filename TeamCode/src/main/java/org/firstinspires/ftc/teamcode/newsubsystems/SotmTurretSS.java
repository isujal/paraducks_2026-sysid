package org.firstinspires.ftc.teamcode.newsubsystems;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsSotm.*;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.TURRET_MAX_HEADING_JUMP;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.TURRET_SERVO_MAX;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.TURRET_SERVO_MIN;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.TURRET_WRITE_TOL;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.GlobalsHive;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/*
 * SHOOT-ON-THE-MOVE TURRET (TeleOpV3). EXTENDS TurretSS - TurretSS itself is not changed.
 *
 * Everything from TurretSS still works the same: servo map, limits, fixed position (toBack / periodic),
 * setTracking, nudgeDeg, goalMode, the static aim helpers, InitSeq.
 * New: updateSotm(pose, velocity, dt)
 *   sotm = false -> plain TurretSS.update(pose) (exactly V2's tracking)
 *   sotm = true  -> AimSolver: aim at the VIRTUAL goal (lead for robot motion + latency), plus:
 *                   - estimated turret position (no encoder): moves toward the command at TURRET_SLEW_DEG_PER_S
 *                   - gateOpen: robot slow enough + turret has (probably) arrived + not at a limit
 * Uses GlobalsSotm.PIVOT_FORWARD/LEFT_IN (V2 dimensions) for the pivot, NOT GlobalsTele.TURRET_OFFSET_*.
 * Targets: GlobalsHive (corrected cell openings), our alliance's hive, NEAREST end (goalMode AUTO);
 *   FORCE_UP = the start-of-match up end (RED south / BLUE north), FORCE_DOWN = the other end.
 *   (SOTM OFF still runs TurretSS.update = GlobalsTele hive values, exactly V2.)
 */
public class SotmTurretSS extends TurretSS {

    private final RobotHardware robot;

    public boolean sotm = true;

    // results (telemetry / drawing)
    public final AimSolver.Result aim = new AimSolver.Result();
    public double vx = 0, vy = 0, omega = 0;        // filtered field velocity (in/s, rad/s)
    public double speed = 0;                        // in/s
    public double estDeg = Double.NaN;              // estimated turret angle (no feedback)
    public double aimErrDeg = 0;                    // |commanded - estimated|
    public boolean gateOpen = false;
    public boolean south = true;                    // which end of our hive is targeted (SOTM mode)
    public String gateWhy = "";

    private double sotmLastWrite = Double.NaN;
    private double sotmLastHeading = Double.NaN;

    public SotmTurretSS(RobotHardware robot) {
        super(robot);
        this.robot = robot;
    }

    /**
     * Call every loop (instead of update(pose)).
     * @param vel follower.velocity() - FIELD frame
     * @param dt  loop time in seconds (for the turret position estimate)
     */
    public void updateSotm(Pose pose, Velocity vel, double dt) {
        // filtered velocity (used by both modes for telemetry / gate)
        double a = Range.clip(VEL_FILTER, 0, 1);
        if (vel != null && !Double.isNaN(vel.vx) && !Double.isNaN(vel.vy) && !Double.isNaN(vel.omega)) {
            vx += a * (vel.vx - vx);
            vy += a * (vel.vy - vy);
            omega += a * (vel.omega - omega);
        }
        speed = Math.hypot(vx, vy);

        if (!sotm) {
            super.update(pose);                     // V2 tracking, untouched
            estimate(commandedDeg, dt);
            gate(false);
            return;
        }

        double x = pose.x(), y = pose.y(), h = pose.heading();
        badPose = Double.isNaN(x) || Double.isNaN(y) || Double.isNaN(h)
                || (!Double.isNaN(sotmLastHeading) && Math.abs(wrapRad(h - sotmLastHeading)) > TURRET_MAX_HEADING_JUMP);
        if (!Double.isNaN(h)) sotmLastHeading = h;
        if (badPose) { gate(true); return; }

        // goal: GlobalsHive cell of OUR hive (AUTO = nearest end, or forced start-up / other end)
        boolean red = RobotHardware.isRed();
        boolean startSouth = GlobalsHive.startUpIsSouth(red);
        switch (goalMode) {
            case FORCE_UP:   south = startSouth; break;
            case FORCE_DOWN: south = !startSouth; break;
            default:         south = GlobalsHive.nearestIsSouth(x, y); break;
        }
        activeHive = south == startSouth ? Hive.UP : Hive.DOWN;
        double[] g = GlobalsHive.cell(red, south);
        goalX = g[0];
        goalY = g[1];

        AimSolver.solve(x, y, h, vx, vy, omega, goalX, goalY, true, aim);
        distance = aim.virtualDist;
        wantedDeg = AimSolver.to360(aim.aimDeg + nudgeDeg);
        commandedDeg = AimSolver.clampDeg(wantedDeg);
        atLimit = Math.abs(AimSolver.wrapDeg(commandedDeg - wantedDeg)) > 1e-6;

        if (tracking) sotmWrite(degToPos(commandedDeg));
        estimate(commandedDeg, dt);
        gate(true);
    }

    /** Call right after follower.setPose() (TurretSS's guard AND this one). */
    @Override
    public void poseWasReset() {
        super.poseWasReset();
        sotmLastHeading = Double.NaN;
    }

    /** Switch SOTM on / off; forces a fresh turret write in the new mode. */
    public void setSotm(boolean on) {
        sotm = on;
        setTracking(tracking);                      // re-sends (or goes back if tracking is OFF)
    }

    @Override
    public void setTracking(boolean on) {
        sotmLastWrite = Double.NaN;                 // force the next SOTM write
        super.setTracking(on);
    }

    // ---------------- internals ----------------

    private void sotmWrite(double pos) {
        pos = Range.clip(pos, TURRET_SERVO_MIN, TURRET_SERVO_MAX);
        if (!Double.isNaN(sotmLastWrite) && Math.abs(pos - sotmLastWrite) < TURRET_WRITE_TOL) return;
        robot.turret1.setPosition(pos);
        robot.turret2.setPosition(pos);
        sotmLastWrite = pos;
        servoPos = pos;
    }

    /** Turret has no encoder: assume it moves toward the command at TURRET_SLEW_DEG_PER_S. */
    private void estimate(double cmdDeg, double dt) {
        if (Double.isNaN(cmdDeg)) return;
        if (Double.isNaN(estDeg)) estDeg = cmdDeg;
        double step = Math.max(0, TURRET_SLEW_DEG_PER_S) * Math.max(0, Math.min(dt, 0.2));
        double diff = cmdDeg - estDeg;
        estDeg = Math.abs(diff) <= step ? cmdDeg : estDeg + Math.signum(diff) * step;
        aimErrDeg = Math.abs(cmdDeg - estDeg);
    }

    private void gate(boolean sotmMode) {
        String why = "";
        if (!tracking) why = "tracking OFF";
        else if (badPose) why = "bad pose";
        else if (atLimit) why = "turret AT LIMIT";
        else if (aimErrDeg > AIM_TOL_DEG) why = String.format("turret moving (%.1f deg)", aimErrDeg);
        else if (sotmMode && speed > MAX_SPEED_IPS) why = String.format("too fast (%.0f in/s)", speed);
        else if (sotmMode && Math.abs(Math.toDegrees(omega)) > MAX_TURN_DPS)
            why = String.format("turning too fast (%.0f deg/s)", Math.toDegrees(omega));
        gateOpen = why.isEmpty();
        gateWhy = gateOpen ? "OPEN" : why;
    }

    private static double wrapRad(double r) {
        return Math.atan2(Math.sin(r), Math.cos(r));
    }
}
