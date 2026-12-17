package org.firstinspires.ftc.teamcode.newsubsystems;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsSotm.*;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.*;

/*
 * SHOOT-ON-THE-MOVE MATH (no hardware - plain numbers in, numbers out).
 *
 * The pollen leaves the turret with the TURRET PIVOT's field velocity added to it. To hit the hive G
 * while moving, aim at a VIRTUAL goal G' = G - v_pivot * t, where t = time of flight to G'.
 * t depends on the distance, which depends on G', so it is solved by repeating 2-3 times.
 *
 *   1. predict the pose LATENCY_S ahead            (x + vx*L, y + vy*L, h + w*L)
 *   2. pivot = predicted pose + PIVOT_FORWARD/LEFT (rotated by the predicted heading)
 *   3. pivot velocity = robot velocity + w x r     (turning moves an off-centre pivot)
 *   4. G' = G;  repeat: t = tof(|G' - pivot|);  G' = G - v_pivot * t
 *   5. turret angle = direction pivot -> G' minus the predicted heading (+ TURRET_TRIM_DEG)
 *
 * Units: inches, seconds, radians in / degrees out (CCW from the robot front, 0..360 before limits).
 * Velocity is FIELD frame (Pedro follower.velocity(): vx, vy in/s, omega rad/s).
 * Same math as tools/sotm-visualiser.html.
 */
public class AimSolver {

    /** One solution (public fields = telemetry / drawing). */
    public static class Result {
        public double predX, predY, predH;      // predicted robot pose
        public double pivotX, pivotY;           // predicted turret pivot
        public double pivotVx, pivotVy;         // pivot field velocity (in/s)
        public double virtualX, virtualY;       // virtual goal
        public double realDist, virtualDist;    // pivot -> real / virtual goal (in)
        public double tof;                      // time of flight to the virtual goal (s)
        public double aimDeg;                   // turret angle to the virtual goal, 0..360, before limits
        public double leadDeg;                  // aimDeg minus the no-motion angle (how much it leads)
    }

    /** Time of flight (s) for a pivot -> goal distance (in). */
    public static double tof(double dist) {
        return Math.max(0, (TOF_BASE_S + dist * TOF_PER_IN) * TOF_SCALE);
    }

    /**
     * Solve the aim. moving = false gives the plain no-motion aim (velocity and latency ignored),
     * using the SAME pivot offset, so both modes are directly comparable.
     */
    public static Result solve(double x, double y, double h, double vx, double vy, double w,
                               double goalX, double goalY, boolean moving, Result out) {
        Result r = out != null ? out : new Result();
        double L = moving ? LATENCY_S : 0;
        if (!moving) { vx = 0; vy = 0; w = 0; }

        // 1. predicted pose
        r.predX = x + vx * L;
        r.predY = y + vy * L;
        r.predH = h + w * L;

        // 2. pivot (robot frame offset rotated into the field)
        double c = Math.cos(r.predH), s = Math.sin(r.predH);
        double offX = PIVOT_FORWARD_IN * c - PIVOT_LEFT_IN * s;
        double offY = PIVOT_FORWARD_IN * s + PIVOT_LEFT_IN * c;
        r.pivotX = r.predX + offX;
        r.pivotY = r.predY + offY;

        // 3. pivot velocity = v + w x r   (w x r in 2D = (-w*ry, w*rx))
        r.pivotVx = vx - w * offY;
        r.pivotVy = vy + w * offX;

        // 4. virtual goal
        r.realDist = Math.hypot(goalX - r.pivotX, goalY - r.pivotY);
        double gx = goalX, gy = goalY, t = tof(r.realDist);
        int n = Math.max(1, SOLVE_ITERATIONS);
        for (int i = 0; i < n; i++) {
            gx = goalX - r.pivotVx * t;
            gy = goalY - r.pivotVy * t;
            t = tof(Math.hypot(gx - r.pivotX, gy - r.pivotY));
        }
        r.virtualX = gx;
        r.virtualY = gy;
        r.virtualDist = Math.hypot(gx - r.pivotX, gy - r.pivotY);
        r.tof = t;

        // 5. turret angle
        double field = Math.atan2(gy - r.pivotY, gx - r.pivotX);
        r.aimDeg = to360(Math.toDegrees(field - r.predH) + TURRET_TRIM_DEG);
        double still = Math.atan2(goalY - r.pivotY, goalX - r.pivotX);
        r.leadDeg = wrapDeg(Math.toDegrees(field - still));
        return r;
    }

    // ==================== speed table (GlobalsTele TRACK_*) ====================

    private static final double[] DIST = new double[6], VEL = new double[6];

    /** Shooter speed (ticks/s) for a pivot -> goal distance, from the TRACK_* table (+ TRACK_VEL_TRIM). */
    public static double tableVelocity(double dist) {
        DIST[0] = TRACK_DIST_1; VEL[0] = TRACK_VEL_1;
        DIST[1] = TRACK_DIST_2; VEL[1] = TRACK_VEL_2;
        DIST[2] = TRACK_DIST_3; VEL[2] = TRACK_VEL_3;
        DIST[3] = TRACK_DIST_4; VEL[3] = TRACK_VEL_4;
        DIST[4] = TRACK_DIST_5; VEL[4] = TRACK_VEL_5;
        DIST[5] = TRACK_DIST_6; VEL[5] = TRACK_VEL_6;
        int n = Math.max(2, Math.min(6, TRACK_POINTS));
        return Math.max(0, TrackingSS.interpolate(DIST, VEL, n, dist) + TRACK_VEL_TRIM);
    }

    // ==================== turret limits (same rule as TurretSS.clampDeg, which is private there) ====================

    /**
     * Angle -> the same direction inside the turret's real range [TurretSS.leftLimitDeg, rightLimitDeg]
     * (can start below 0). Outside the range (dead zone) -> the nearer limit. Result goes into TurretSS.degToPos().
     */
    public static double clampDeg(double deg) {
        double lo = TurretSS.leftLimitDeg(), hi = TurretSS.rightLimitDeg();
        for (double d : new double[]{deg, deg - 360, deg + 360}) {
            if (d >= lo && d <= hi) return d;
        }
        double toLo = Math.abs(wrapDeg(deg - lo)), toHi = Math.abs(wrapDeg(deg - hi));
        return toLo <= toHi ? lo : hi;
    }

    public static double to360(double deg) {
        double d = deg % 360.0;
        return d < 0 ? d + 360.0 : d;
    }

    public static double wrapDeg(double d) {
        d = to360(d);
        return d > 180 ? d - 360 : d;
    }
}
