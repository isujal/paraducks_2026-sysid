package org.firstinspires.ftc.teamcode.hardware;

import com.acmerobotics.dashboard.config.Config;

@Config
public class GlobalsAuto {

    // ==================== HIVE CAM (subsystems/HiveCamSS, tip detection, not used yet) ====================
    // Copied from Sankalp Quickstart GlobalsAuto. TODO V2: every number below is SANKALP's camera mount -
    // re-measure on V2 (camera height / tilt / orientation from the mech mentor's CAD).
    // TIPPED UP = one of the target CELL's tags seen with its centre at least CAM_TIP_HEIGHT_IN above the tiles,
    //             for CAM_TIP_CONFIRM_S in a row.  (manual 9.6: lowered CELL bottom ~25.5 in, raised CELL ~45 in+)
    // Tag height = CAM_HEIGHT_IN + forward * sin(CAM_PITCH_DEG) + up * cos(CAM_PITCH_DEG)   (camera-relative tag pose)
    public static String CAM_WEBCAM_NAME = "Webcam 1"; // robot configuration name   TODO V2: check the config
    public static double CAM_HEIGHT_IN = 17.0;        // camera lens height above the tiles (MEASURE)
    public static double CAM_PITCH_DEG = 20.0;        // camera tilted UP from level, degrees (MEASURE)
    public static boolean CAM_UPSIDE_DOWN = true;     // camera mounted upside down: flips the tag pose up / right signs
    public static double CAM_TIP_HEIGHT_IN = 52.0;    // tag centre higher than this = CELL raised (Sankalp field read: tipped ~57.8 in)
    public static double CAM_TIP_CONFIRM_S = 0.3;     // must stay "tipped" this long (no single-frame mistakes)
    public static double CAM_LATEST_SHOOT_S = 20.0;   // autos: seconds after START to stop waiting for the tip
    public static boolean CAM_SHOOT_IF_NO_TIP = true; // autos: no tip by CAM_LATEST_SHOOT_S -> true = shoot anyway, false = just park
    // lens: 0 = let the SDK estimate (heights less exact). From a calibration at 640 x 480: fx, fy (pixels), cx, cy.
    public static double CAM_FX = 0, CAM_FY = 0, CAM_CX = 0, CAM_CY = 0;
    // detection range / reliability (SDK "ConceptAprilTagOptimizeExposure"):
    public static int CAM_DECIMATION = 1;             // 1 = finds small / far tags (SDK default 2 misses 3.25 in tags at 2+ tiles)
    public static boolean CAM_EXPOSURE_MANUAL = false; // false = camera auto exposure (blurry, washed-out tags)
    public static int CAM_EXPOSURE_MS = 6;            // short = sharp tags; lower until detection gets unreliable, then +1..2
    public static int CAM_GAIN = 200;                 // raise if the picture is too dark
    public static double CAM_SPINUP_TIMEOUT_S = 3.0;  // autos: flywheel starts only after the tip -> max wait for speed
    public static boolean CAM_LIVE_VIEW = true;       // Driver Hub camera stream + tag drawing. false = less CPU (set before startCamera())

    // ==================== LIMELIGHT (hardware/VisionHardware, not used yet) ====================
    public static String LL_NAME = "limelight";       // robot configuration name   TODO V2: only if a Limelight is fitted
    public static int LL_PIPELINE = 0;
    public static int LL_POLL_HZ = 100;               // how often the SDK asks the Limelight for results

    // ==================== AUTOS (opmodes/auto, sequences/auto/AutoSequences) ====================
    // Read when the auto starts (first loop after START): Dashboard edits made during INIT are used.
    // Shared numbers that TeleOp also uses stay in GlobalsTele: FEED_DELAY_S, CLEAR_S, SHOT_MAX_S, ALL_BROKEN_S,
    // SHOOTER_READY_TOL, Internal_kP/kI/kD/kF, INTAKE/FEEDER powers, servo positions (FEEDLOCK_*, INTAKEDEPLOY_*,
    // FLOWERRAMP_*, HOOD_*), TURRET_SERVO_MIN / MAX.

    // ---- paths ----
    public static double AUTO_PATH_TIMEOUT_S = 4.0;       // short paths: a path that takes longer is cut off (robot holds where it is)
    public static double AUTO_LONG_PATH_TIMEOUT_S = 6.0;  // gardenToShoot, gardenToFlowerShoot, shootToFlower2

    // ---- shooting ----
    public static double AUTO_SPINUP_TIMEOUT_S = 2.0;     // wait at most this long for "shooter ready" (SHOOTER_READY_TOL), then shoot anyway
    public static double AUTO_SHOOT_EXTRA_S = 0.2;        // after the beams are clear for CLEAR_S, wait this much more before closing the feedLock

    // ---- intake: timeout counts from ARRIVING (ends sooner when full: b1 && b2 && b3 && (b4 || b5)) ----
    public static double AUTO_GARDEN_INTAKE_S = 0.8;
    public static double AUTO_FLOWER_INTAKE_S = 0.8;      // top flower and flower 2
    public static double AUTO_ALLIANCE_INTAKE_S = 0.8;

    // ---- flower ramp timing: each move by path fraction (_AT, 0..1) OR seconds after that path starts (_S) ----
    // _BY_SECONDS = false -> _AT is used (like AtPathFraction), true -> _S (AtPathSeconds). Either way it also
    // happens when the path ends first.
    // DOWN + deploy MID before reaching a flower (or it gets stuck):

    public static double AUTO_RAMP_DOWN_GARDEN_AT = 0.7;   public static double AUTO_RAMP_DOWN_GARDEN_S = 2.0;   public static boolean AUTO_RAMP_DOWN_GARDEN_BY_SECONDS = false;   // unchanged
    public static double AUTO_RAMP_DOWN_FLOWER2_AT = 0.7;  public static double AUTO_RAMP_DOWN_FLOWER2_S = 2.5;  public static boolean AUTO_RAMP_DOWN_FLOWER2_BY_SECONDS = false;  // was 0.8
    public static double AUTO_RAMP_UP_TOP_AT = 0.5;        public static double AUTO_RAMP_UP_TOP_S = 0.5;        public static boolean AUTO_RAMP_UP_TOP_BY_SECONDS = false;        // was 0.2
    public static double AUTO_RAMP_UP_FLOWER2_AT = 0.5;    public static double AUTO_RAMP_UP_FLOWER2_S = 0.5;    public static boolean AUTO_RAMP_UP_FLOWER2_BY_SECONDS = false;    // was 0.2



    public static double AUTO_GARDEN_SPEED = 0.2;   // garden path speed, 0..1 of max path speed
//    public static double AUTO_RAMP_DOWN_GARDEb N_AT = 0.7;   public static double AUTO_RAMP_DOWN_GARDEN_S = 2.0;   public static boolean AUTO_RAMP_DOWN_GARDEN_BY_SECONDS = false;   // gardenToShoot / gardenToFlowerShoot
//    public static double AUTO_RAMP_DOWN_FLOWER2_AT = 0.8;  public static double AUTO_RAMP_DOWN_FLOWER2_S = 2.5;  public static boolean AUTO_RAMP_DOWN_FLOWER2_BY_SECONDS = false;  // shootToFlower2
//    // UP again, only once the robot has left the flower:
//    public static double AUTO_RAMP_UP_TOP_AT = 0.2;        public static double AUTO_RAMP_UP_TOP_S = 0.5;        public static boolean AUTO_RAMP_UP_TOP_BY_SECONDS = false;        // top flower: on the path leaving the shoot pose (shootToFlower2 / park)
//    public static double AUTO_RAMP_UP_FLOWER2_AT = 0.2;    public static double AUTO_RAMP_UP_FLOWER2_S = 0.5;    public static boolean AUTO_RAMP_UP_FLOWER2_BY_SECONDS = false;    // flower 2: on flower2ToShoot

    // ---- turret (servo position, NO tracking) + shooter velocity (ticks/s) at each shoot pose ----
    // The turret goes to the value while driving to that pose; the shooter speed is set at the same time.
    // Start values = TurretSS math for the NEAREST hive cell (V2 turret map, pivot -2.09 in): tune on the field.
    // RED and BLUE are point mirrors, so they start equal. Velocities start at GlobalsTele.SHOOTER_VELOCITY.
    // paraducks_*_up_2_tip_park: START (37.75, 5.75, 180), FLOWER_SHOOT (46.75, 128.75, 90)
    public static double RED_UP2_TURRET_START = 0.656/*0.671*/,  RED_UP2_VEL_START = 2100;     // nearest cell 49.8 in
    public static double RED_UP2_TURRET_SHOOT = 0.553,  RED_UP2_VEL_SHOOT = 2100;     // nearest cell 39.0 in
    public static double BLUE_UP2_TURRET_START =0.656/*0.671*/, BLUE_UP2_VEL_START = 2100;
    public static double BLUE_UP2_TURRET_SHOOT = 0.553, BLUE_UP2_VEL_SHOOT = 2100;
    // paraducks_*_up_2_tip_park_backup: START, SHOOT (46.75, 124.75, 90)
    public static double RED_UP2B_TURRET_START = 0.656/*0.671*/,  RED_UP2B_VEL_START = 2100;
    public static double RED_UP2B_TURRET_SHOOT = 0.557,  RED_UP2B_VEL_SHOOT = 2100;   // nearest cell 35.2 in
    public static double BLUE_UP2B_TURRET_START = 0.656/*0.671*/, BLUE_UP2B_VEL_START = 2100;
    public static double BLUE_UP2B_TURRET_SHOOT = 0.557, BLUE_UP2B_VEL_SHOOT = 2100;
    // paraducks_*_up_3_tip_park: START, SHOOT (46.75, 128.75, 90), SHOOT_2 (= START)
    public static double RED_UP3_TURRET_START = 0.656/*0.671*/,  RED_UP3_VEL_START = 2100;
    public static double RED_UP3_TURRET_SHOOT = 0.553,  RED_UP3_VEL_SHOOT = 2100;
    public static double RED_UP3_TURRET_SHOOT2 = 0.656/*0.671*/, RED_UP3_VEL_SHOOT2 = 2100;
    public static double BLUE_UP3_TURRET_START = 0.656/*0.671*/,  BLUE_UP3_VEL_START = 2100;
    public static double BLUE_UP3_TURRET_SHOOT = 0.553,  BLUE_UP3_VEL_SHOOT = 2100;
    public static double BLUE_UP3_TURRET_SHOOT2 = 0.656/*0.671*/, BLUE_UP3_VEL_SHOOT2 = 2100;
    // paraducks_*_up_3_tip_park_backup: START, SHOOT (46.75, 124.75, 90), SHOOT_2 (= START)
    public static double RED_UP3B_TURRET_START = 0.656/*0.671*/,  RED_UP3B_VEL_START = 2100;
    public static double RED_UP3B_TURRET_SHOOT = 0.557,  RED_UP3B_VEL_SHOOT = 2100;
    public static double RED_UP3B_TURRET_SHOOT2 = 0.656/*0.671*/, RED_UP3B_VEL_SHOOT2 = 2100;
    public static double BLUE_UP3B_TURRET_START = 0.656/*0.671*/,  BLUE_UP3B_VEL_START = 2100;
    public static double BLUE_UP3B_TURRET_SHOOT = 0.557,  BLUE_UP3B_VEL_SHOOT = 2100;
    public static double BLUE_UP3B_TURRET_SHOOT2 = 0.656/*0.671*/, BLUE_UP3B_VEL_SHOOT2 = 2100;
}
