package org.firstinspires.ftc.teamcode.hardware;

import com.acmerobotics.dashboard.config.Config;

/*
 * HIVE CELL TARGETS - corrected 2026-12-15 (used by TeleOpV3 / SotmTurretSS and ShotTableLogger).
 * GlobalsTele's RED_/BLUE_UP_/DOWN_ values are NOT changed (V1 / V2 still use them).
 *
 * SOURCE: BIOBUZZ Competition Manual V1 §9.6, Figs 9-9 to 9-11, cross-checked with FIRST's field CAD
 * (via the zenith_repo biobuzz.field.json transcription):
 *   - hive pivots at x = -12.75 (RED) / +12.75 (BLUE) from the field centre, y = 0
 *   - cell inner faces 18.84 in apart, each cell 12.04 in deep -> outer face 21.46 in along the bar,
 *     bar tilted 30 deg -> 18.58 in from the pivot in plan
 *   - UP-cell opening 53.5 .. 65.6 in off the floor (aim 59.5), 20 in wide, facing OUTWARD along y
 *   - the UP end swaps on every tip; at the start RED's up cell is the SOUTH (audience) end, BLUE's the NORTH
 *
 * PEDRO FRAME here: (0,0) bottom-left, field 141.5 in, centre 70.75; +x towards BLUE, +y away from the audience.
 *   x = 70.75 -/+ 12.75,  y = 70.75 -/+ 18.58  (target = centre of the cell's OPENING, in plan)
 * If your Pedro field is 144 in (centre 72), add 1.25 to every number.
 */
@Config
public class GlobalsHive {
    public static double RED_HIVE_X = 58.00;
    public static double BLUE_HIVE_X = 83.50;
    public static double SOUTH_CELL_Y = 52.17;   // audience end (RED's up cell at the start)
    public static double NORTH_CELL_Y = 89.33;   // far end      (BLUE's up cell at the start)

    public static double AIM_Z_IN = 59.5;            // middle of the up-cell opening (53.5 .. 65.6 in)
    public static double OPENING_BOTTOM_Z_IN = 53.5;
    public static double OPENING_TOP_Z_IN = 65.6;
    public static double OPENING_WIDTH_IN = 20;

    // Pollen exit height above the floor - MEASURE and set (logged with every shot; 0 = not measured yet)
    public static double SHOOTER_EXIT_Z_IN = 0;

    /** Cell target {x, y} of OUR alliance's hive: south (true) or north (false) end. */
    public static double[] cell(boolean red, boolean south) {
        return new double[]{red ? RED_HIVE_X : BLUE_HIVE_X, south ? SOUTH_CELL_Y : NORTH_CELL_Y};
    }

    /** True when the SOUTH end of our hive is nearer to (x, y) than the north end. */
    public static boolean nearestIsSouth(double x, double y) {
        return Math.abs(y - SOUTH_CELL_Y) <= Math.abs(y - NORTH_CELL_Y);
    }

    /** Start-of-match UP end: RED south, BLUE north. */
    public static boolean startUpIsSouth(boolean red) {
        return red;
    }

    /**
     * Angle (deg) between the shot direction (pivot -> cell) and the cell opening's INWARD direction.
     * 0 = shooting straight into the opening; 90 = from the side (hits the cell wall); > 90 = from behind.
     * South opening faces -y (inward = +y); north opening faces +y (inward = -y).
     */
    public static double angleOffOpening(double pivotX, double pivotY, double cellX, double cellY, boolean south) {
        double dx = cellX - pivotX, dy = cellY - pivotY;
        double inwardY = south ? 1 : -1;
        double cos = (dy * inwardY) / Math.max(1e-9, Math.hypot(dx, dy));
        return Math.toDegrees(Math.acos(Math.max(-1, Math.min(1, cos))));
    }
}
