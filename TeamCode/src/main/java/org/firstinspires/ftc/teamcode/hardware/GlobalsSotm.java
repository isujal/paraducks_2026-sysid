package org.firstinspires.ftc.teamcode.hardware;

import com.acmerobotics.dashboard.config.Config;

/*
 * SHOOT ON THE MOVE (SOTM) - TeleOpV3 only. All values live on FTC Dashboard (Config -> GlobalsSotm).
 * Nothing here is used by TeleOpV1 / V2 / TurretSS / ShooterSS.
 * Still shared with GlobalsTele: the turret SERVO MAP (TURRET_LEFT_90 / BACK / RIGHT_90, SERVO_MIN / MAX,
 * TURRET_TRIM_DEG, TURRET_WRITE_TOL), the hive positions, the speed table (TRACK_*), SHOOTER_* values.
 */
@Config
public class GlobalsSotm {

    // ==================== ROBOT SIZE (V2, approximate, 2026-12-14) ====================
    // chassis 362 mm long (430 mm with the intake deployed), 302 mm wide; wheelbase 238 mm, track 248 mm.
    public static double ROBOT_LENGTH_IN = 14.25;   // chassis only (drawing on Dashboard)
    public static double ROBOT_WIDTH_IN = 11.89;

    // Turret pivot from the robot centre (the Pedro pose point = centre of the chassis), robot frame.
    // Turret centre 128 mm from the back, centred in width: 362/2 - 128 = 53 mm = 2.09 in BEHIND the centre.
    public static double PIVOT_FORWARD_IN = -2.09;  // + = towards the robot front
    public static double PIVOT_LEFT_IN = 0;         // + = towards the robot left

    // ==================== TIME OF FLIGHT (GUESS - tune with SOTM_TOF_SCALE) ====================
    // tof(d) = (TOF_BASE_S + d * TOF_PER_IN) * TOF_SCALE      d = turret pivot -> goal (in)
    // Start guess: ~200 in/s horizontal pollen speed + 0.10 s -> 72 in = 0.46 s.
    public static double TOF_BASE_S = 0.10;
    public static double TOF_PER_IN = 0.005;
    public static double TOF_SCALE = 1.0;           // driving past the hive: shots land BEHIND -> raise, AHEAD -> lower

    // ==================== PREDICTION ====================
    public static double LATENCY_S = 0.10;          // loop + servo + feed delay: aim where the robot WILL be
    public static int SOLVE_ITERATIONS = 3;         // virtual-goal fixed-point iterations (3 is plenty)
    public static double VEL_FILTER = 0.5;          // 0..1 low-pass on odometry velocity (1 = no filter)

    // ==================== TURRET MODEL (Axon Max, no feedback) ====================
    public static double TURRET_SLEW_DEG_PER_S = 300;  // estimated turret turn speed - used to guess when it has arrived

    // ==================== SHOOT GATE (RB allowed only when all are true) ====================
    public static double MAX_SPEED_IPS = 40;        // robot speed limit while shooting (in/s)
    public static double MAX_TURN_DPS = 120;        // robot turn-rate limit while shooting (deg/s)
    public static double AIM_TOL_DEG = 3;           // estimated turret error must be under this
    public static boolean PAUSE_FEED_WHEN_GATE_CLOSED = false;  // mid-burst: stop feeding while the gate is closed

    // ==================== SHOOTER SPEED ====================
    // false: shooter ON = GlobalsTele.SHOOTER_VELOCITY (like V2).
    // true:  shooter ON = speed table (GlobalsTele TRACK_*) at the distance used for aiming
    //        (virtual distance with SOTM on, real distance with SOTM off). Turn on once the table is filled in.
    public static boolean USE_SPEED_TABLE = false;

    // ==================== START STATE ====================
    public static boolean SOTM_AT_START = true;
}
