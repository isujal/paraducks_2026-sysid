package org.firstinspires.ftc.teamcode.hardware;

import com.acmerobotics.dashboard.config.Config;

@Config
public class GlobalsTele {

//    Robot Dimentions - all the values are approxiamte
//    width 302mm
//    length 430mm(with intakedeloy)
//    length 362mm(only chassis)
//    wheel base 238mm
//    trackwidth 248mm
//
//    turret sits in the mid wrt width
//    turret centre sits 128mm from back(turret centre is more at back),
    // ==================== DRIVE ====================
    public static double STRAFE_SPEED = 1.0;
    public static double TURN_SPEED = 0.6;

    // ==================== INTAKE + FEEDER ====================
    public static double INTAKE_POWER = 1.0 ;        // cycle: intaking
    public static double FEEDER_POWER = 0.8;

    public static double REVERSE_POWER = 0.4;       // X held (eject)
    public static double PURGE_POWER = 1.0;         // dpad right

    public static double INTAKE_POWER_SLOW = 0.8;   // shooting step (INTAKE.SLOW)
    public static double FEEDER_POWER_SLOW = 0.8;   // shooting step (FEEDER.SLOW)

    // ==================== SHOOTER ====================
    public static double SHOOTER_VELOCITY = 2100;   // ticks/s (both motors)
    public static double SHOOTER_SLOW_VEL = 1200;      // ticks/s, SHOOTER.IDLE (running, not shooting) - TODO tune
    public static double SHOOTER_READY_TOL = 80;    // "Shooter Ready": |error| under this (ticks/s) - RB only shoots when ready
    public static double SHOOTER_VOLTAGE_STEP = 0.15; // re-send hub PIDF when the battery moved more than this (V)

    public static double Internal_kP = 30;
    public static double Internal_kI = 0;
    public static double Internal_kD = 0;
    public static double Internal_kF = 11;

    public static boolean SHOOTER_VOLTAGE_COMP = true;
    public static double NOMINAL_VOLTAGE = 12.6;

    public static double External_kP = 0.001, External_kI = 0, External_kD = 0, External_kF = 0.00038;
    public static double External_kS = 0.001, External_kV = 0, External_kA = 0;

    // ==================== SERVOS ====================

    public static double FEEDLOCK_PASS = 0.35;    // pollen can pass into the shooter
    public static double FEEDLOCK_BLOCK = 0.5;   // feeder blocked

    public static double INTAKEDEPLOY_UP = 0.34;
    public static double INTAKEDEPLOY_MID = 0.47;
    public static double INTAKEDEPLOY_DOWN = 0.495;

    public static double FLOWERRAMP_UP = 0.80;
    public static double FLOWERRAMP_MID = 0.75;
    public static double FLOWERRAMP_DOWN = 0.44;

    public static double HOOD_INIT = 0.50;
    public static double HOOD_UP = 0.50;
    public static double HOOD_TRIM = 0.00;

    // ==================== TURRET TRACKING (TurretSS) ====================
    // Turret angle = degrees from the robot FRONT, counter-clockwise + (left = +90, back = 180, right = 270).
    // Both turret servos get the same position, piecewise linear.
    // TODO V2: the servo numbers and pivot offset below are SANKALP's (measured 2026-12-03) - re-measure on V2
    //          (turret pivot pose from the mech mentor's CAD).
//    0.78
//    0.094
    public static double TURRET_LEFT_90 = 0.31;   // servo at +90  (robot's left)   - measured V2
    public static double TURRET_BACK = 0.515;     // servo at 180  (robot's back)   - measured V2
    public static double TURRET_RIGHT_90 = 0.72;  // servo at 270  (robot's right)  - measured V2
    public static double TURRET_SERVO_MIN = 0.01;  // hard limits (V2): 0.1 = -2 deg (just left of the front, anticlockwise end)
    public static double TURRET_SERVO_MAX = 0.78; //   0.78 = 296 deg (wiring). Front-right 296..358 deg can't be reached -> nearest limit, AT LIMIT
    public static double TURRET_TRIM_DEG = 0;     // small aim correction, + = more counter-clockwise (left)
    // turret pivot from the robot centre (Sankalp: robot 17.5 long x 11.5 wide, pivot 5.2 in from the back, centred)
    public static double TURRET_OFFSET_FORWARD = -2.09;   // + = towards the robot front  TODO V2
    public static double TURRET_OFFSET_LEFT = 0;          // + = towards the robot left   TODO V2
    public static double TURRET_WRITE_TOL = 0.002;        // skip tiny servo writes (less jitter)
    public static double TURRET_MAX_HEADING_JUMP = 0.5;   // rad per loop; bigger = bad pose reading, ignored
    // goals (field inches, Pedro 141.5 x 141.5, (0,0) bottom-left) - two hives per alliance (BiobuzzV1 / Sankalp)
    // UP = the alliance's hive with 3 pollen (field diagram). For RED that is the LOWER one (smaller y),
    // for BLUE the upper one - the field is the same after a 180 deg turn.


    //    public static double RED_UP_X = 57.75, RED_UP_Y = 52.75; //52.53
    //    public static double RED_DOWN_X = 57.75, RED_DOWN_Y = 88.75; // 87.14;//85.59;
    //    public static double BLUE_UP_X = 83.75, BLUE_UP_Y = 88.75; // 87.14;
    //    public static double BLUE_DOWN_X = 83.75, BLUE_DOWN_Y =52.75;// 52.53;//49.61;

    public static double RED_UP_X = 58.00,  RED_UP_Y = 52.17;
    public static double RED_DOWN_X = 58.00, RED_DOWN_Y = 89.33;
    public static double BLUE_UP_X = 83.50,  BLUE_UP_Y = 89.33;
    public static double BLUE_DOWN_X = 83.50, BLUE_DOWN_Y = 52.17;

    // ==================== HUB TRACKING (TrackingSS, not used yet) ====================
    // Lookup table: turret pivot -> hive distance (in) => flywheel velocity (ticks/s). Hood is NOT tracked.
    // Linear interpolation between neighbouring points; outside the table the end point is held.
    // Points 1..TRACK_POINTS are used; DIST must go UP from point to point.
    // TODO tune: all points start FLAT (= SHOOTER_VELOCITY), so tracking changes nothing until measured.
    public static int TRACK_POINTS = 5;            // how many of the 6 points below are used (2..6)
    public static double TRACK_DIST_1 = 24,  TRACK_VEL_1 = 1900;
    public static double TRACK_DIST_2 = 48,  TRACK_VEL_2 = 1900;
    public static double TRACK_DIST_3 = 72,  TRACK_VEL_3 = 1900;
    public static double TRACK_DIST_4 = 96,  TRACK_VEL_4 = 1900;
    public static double TRACK_DIST_5 = 120, TRACK_VEL_5 = 1900;
    public static double TRACK_DIST_6 = 144, TRACK_VEL_6 = 1900;
    public static double TRACK_VEL_TRIM = 0;       // ticks/s added to every table velocity
    public static double TRACK_DIST_FILTER = 0.3;  // 0..1 low-pass on the distance (1 = no filter) - stops odometry noise jittering the target
    public static double TRACK_VEL_WRITE_TOL = 10; // target only counts as "changed" past this (fewer hub writes later)
//    public static double HIVE_HALF_Y = 70.75;    // NOT USED since 2026-12-04 (goal mode AUTO now picks the NEAREST hive)
    // ==================== DRIVE POSE (TeleOpV1) ====================
    // field-centric "forward" = away from the drivers: RED drivers at x = 0, BLUE at x = 141.5
    public static double RED_DRIVER_DEG = 0;      // field heading the RED drivers look along
    public static double BLUE_DRIVER_DEG = 180;
    // pose resets (field inches / degrees). START = alliance start when no auto pose is saved.
    // TODO V2: these are SANKALP's numbers (robot 17.5 long, 11.5 wide, pushed into the corner facing along x).
    //          Re-calculate with V2's robot size (half length / half width from the walls) and V2's start spot.
    public static double RED_START_X = 53.38, RED_START_Y = 9.2, RED_START_H = 90;
    public static double BLUE_START_X = 88.12, BLUE_START_Y = 132.3, BLUE_START_H = -90;
    public static double RED_CORNER1_X = 8.75, RED_CORNER1_Y = 5.75, RED_CORNER1_H = 0;        // bottom-left
    public static double RED_CORNER2_X = 8.75, RED_CORNER2_Y = 135.75, RED_CORNER2_H = 0;      // top-left
    public static double BLUE_CORNER1_X = 132.75, BLUE_CORNER1_Y = 135.75, BLUE_CORNER1_H = 180; // top-right
    public static double BLUE_CORNER2_X = 132.75, BLUE_CORNER2_Y = 5.75, BLUE_CORNER2_H = 180;   // bottom-right
    public static boolean USE_AUTO_END_POSE = true;   // TeleOp starts from where the last auto ended (RobotHardware.currentPose)

//    // ==================== BEAMS ====================
//    public static boolean B1_BROKEN_WHEN_LOW = true;
//    public static boolean B2_BROKEN_WHEN_LOW = true;
//    public static boolean B3_BROKEN_WHEN_LOW = true;
//    public static boolean B4_BROKEN_WHEN_LOW = true;
//    public static boolean B5_BROKEN_WHEN_LOW = true;

//    // ==================== CYCLE  ====================
    public static double ALL_BROKEN_S = 0.07;      // FULL condition held this long -> FULL (TeleOp and IntakeUntilFull: b1&&b2&&b3&&(b4||b5))
    public static double FEED_DELAY_S = 0.15;      // shot: flap opens, feeding starts this much later
    public static double CLEAR_S = 0.5;            // shot ends when b1-b5 are clear this long
    public static double SHOT_MAX_S = 2.0;         // shot ends anyway after this long, even with pollen inside
//    public static boolean AUTO_NEXT_CYCLE = true;  // after a shot start intaking by itself

}
