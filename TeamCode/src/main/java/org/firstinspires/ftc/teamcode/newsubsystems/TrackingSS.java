package org.firstinspires.ftc.teamcode.newsubsystems;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.*;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.Range;

/*
 * HUB TRACKING - flywheel velocity from the odometry distance to the hive. Hood is NOT tracked.
 * (Optimised from BiobuzzV1 TrackingSS. NOT used anywhere yet - review before wiring it in.)
 *
 * What changed from V1:
 *   - turret aiming removed: TurretSS already does it (same pivot, same hive choice)
 *   - one flywheel, velocity only (V1 had pollen + nectar, rpm + hood)
 *   - V1's single "per inch" slope around one shoot pose  ->  a LOOKUP TABLE of measured points
 *     (GlobalsTele TRACK_DIST_n / TRACK_VEL_n), linear interpolation between them,
 *     end point held outside the table
 *   - distance = turret PIVOT -> hive (TurretSS.distanceToGoal), not robot centre -> hive
 *   - instance class, no static robot / follower; no hardware writes (it only calculates)
 *   - low-pass filter on the distance (TRACK_DIST_FILTER) so odometry noise doesn't jitter the target
 *   - velocityChanged flag so the caller can skip tiny writes
 *
 * Usage later (every loop, after follower.update()):
 *   trackingSS.update(follower.pose());                                // nearest hive (same as TurretSS AUTO)
 *   trackingSS.update(follower.pose(), turretSS.goalX, turretSS.goalY); // or exactly the turret's goal
 *   -> trackingSS.targetVelocity
 *
 * Tuning: park at a few distances, find the velocity that scores, put it in the table
 * (distance from telemetry: trackingSS.rawDistance).
 */
public class TrackingSS {

    private static final int MAX_POINTS = 6;

    // results (telemetry)
    public double goalX, goalY;
    public double rawDistance = Double.NaN;   // this loop's pivot -> goal distance (in)
    public double distance = Double.NaN;      // filtered distance used for the table (in)
    public double targetVelocity = 0;         // ticks/s
    public boolean belowTable = false, aboveTable = false;   // distance outside the measured points
    public boolean velocityChanged = false;
    public boolean badPose = false;

    private double lastSentVelocity = Double.NaN;

    // table copied out of GlobalsTele each update (so Dashboard edits apply live)
    private final double[] dist = new double[MAX_POINTS];
    private final double[] vel = new double[MAX_POINTS];

    /** Aim at the alliance's nearest hive (same rule as TurretSS goal mode AUTO). */
    public void update(Pose pose) {
        if (pose == null) {
            badPose = true;
            return;
        }
        double[] g = TurretSS.hive(TurretSS.nearestIsUp(pose.x(), pose.y()));
        update(pose, g[0], g[1]);
    }

    /** Aim at a given goal (e.g. turretSS.goalX / goalY, so FORCE_UP / FORCE_DOWN match the turret). */
    public void update(Pose pose, double goalX, double goalY) {
        badPose = pose == null || Double.isNaN(pose.x()) || Double.isNaN(pose.y()) || Double.isNaN(pose.heading());
        if (badPose) return;   // keep the last output

        this.goalX = goalX;
        this.goalY = goalY;
        rawDistance = TurretSS.distanceToGoal(pose, goalX, goalY);

        double a = Range.clip(TRACK_DIST_FILTER, 0, 1);
        distance = Double.isNaN(distance) ? rawDistance : distance + a * (rawDistance - distance);

        int n = loadTable();
        targetVelocity = Math.max(0, interpolate(dist, vel, n, distance) + TRACK_VEL_TRIM);

        belowTable = distance < dist[0];
        aboveTable = distance > dist[n - 1];

        velocityChanged = Double.isNaN(lastSentVelocity) || Math.abs(targetVelocity - lastSentVelocity) > TRACK_VEL_WRITE_TOL;
    }

    /** Call after actually sending targetVelocity, so velocityChanged compares against it. */
    public void markVelocitySent() {
        lastSentVelocity = targetVelocity;
        velocityChanged = false;
    }

    /** Forget the filter and the last-sent value (e.g. after follower.setPose()). */
    public void reset() {
        distance = Double.NaN;
        lastSentVelocity = Double.NaN;
    }

    // ==================== table ====================

    /** Copies the GlobalsTele points into the arrays, returns how many are used (2..6). */
    private int loadTable() {
        dist[0] = TRACK_DIST_1; vel[0] = TRACK_VEL_1;
        dist[1] = TRACK_DIST_2; vel[1] = TRACK_VEL_2;
        dist[2] = TRACK_DIST_3; vel[2] = TRACK_VEL_3;
        dist[3] = TRACK_DIST_4; vel[3] = TRACK_VEL_4;
        dist[4] = TRACK_DIST_5; vel[4] = TRACK_VEL_5;
        dist[5] = TRACK_DIST_6; vel[5] = TRACK_VEL_6;
        return Range.clip(TRACK_POINTS, 2, MAX_POINTS);
    }

    /**
     * Piecewise-linear lookup. xs must go up. Outside [xs[0], xs[n-1]] the end value is held.
     * A pair of points with the same x is skipped (no divide by zero).
     */
    public static double interpolate(double[] xs, double[] ys, int n, double x) {
        if (x <= xs[0]) return ys[0];
        if (x >= xs[n - 1]) return ys[n - 1];
        for (int i = 1; i < n; i++) {
            if (x <= xs[i]) {
                double span = xs[i] - xs[i - 1];
                if (span <= 1e-9) return ys[i];
                double t = (x - xs[i - 1]) / span;
                return ys[i - 1] + t * (ys[i] - ys[i - 1]);
            }
        }
        return ys[n - 1];
    }
}
