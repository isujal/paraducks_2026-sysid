package org.firstinspires.ftc.teamcode.testcodes.ShooterSS;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.ALL_BROKEN_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.CLEAR_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.FEED_DELAY_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.SHOOTER_READY_TOL;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.SHOT_MAX_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.TURRET_SERVO_MAX;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.TURRET_SERVO_MIN;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.TURRET_WRITE_TOL;
import static org.firstinspires.ftc.teamcode.hardware.RobotHardware.blocked;
import static org.firstinspires.ftc.teamcode.hardware.RobotHardware.pressed;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.hardware.GlobalsHive;
import org.firstinspires.ftc.teamcode.hardware.GlobalsSotm;
import org.firstinspires.ftc.teamcode.hardware.GlobalsTele;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.newsubsystems.AimSolver;
import org.firstinspires.ftc.teamcode.newsubsystems.IntakeSS;
import org.firstinspires.ftc.teamcode.newsubsystems.TurretSS;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.io.PrintWriter;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/*
 * SHOT TABLE LOGGER - build the shooter table (speed + hood vs position) and save every burst to the SD card.
 * Standalone: RobotHardware + IntakeSS (feeding) + Pedro follower (pose) + turret map. Nothing else uses it.
 *
 * TARGET: our alliance's hive (GlobalsHive corrected cells), NEAREST end. The turret auto-aims at it
 *   (pivot = GlobalsSotm.PIVOT_FORWARD/LEFT_IN). Logged per burst: robot pose, pivot, cell, dx, dy, distance,
 *   angle off the cell opening (0 = straight in, 90 = from the side), turret, speed, hood, PIDF, battery, result.
 *
 * FILE: /sdcard/FIRST/shot_table.csv (appended; header written once). Pull it with Android Studio's
 *   Device Explorer or adb:  adb pull /sdcard/FIRST/shot_table.csv
 *
 * ---------------------------------- INIT (gamepad 1) ----------------------------------
 *   RB / LB  alliance RED / BLUE
 *
 * ---------------------------------- GAMEPAD 1 (robot) ----------------------------------
 *   Sticks   drive (robot centric)                LB  intake ON / OFF (stops itself when full)
 *   B        shooter ON / OFF                     RB  SHOOT a burst (only when the shooter is READY)
 *   X hold   reverse / flush
 *   Right / left stick click  pose reset at corner 1 / 2 (V2 size: RED bottom-left / top-left,
 *                             BLUE top-right / bottom-right, robot BACK against the side wall, facing along x)
 *
 * ---------------------------------- GAMEPAD 2 (tuning + logging) ----------------------------------
 *   DPAD UP / DOWN     TEST_VEL + / - VEL_STEP          DPAD RIGHT / LEFT   HOOD_POS + / - HOOD_STEP
 *   RB / LB            turret nudge + / - NUDGE_STEP_DEG (+ = left)          Y   turret auto-aim ON / OFF (OFF = back)
 *   B                  scored count +1 (0..4, wraps)    X   note: OK / OVER / UNDER / LEFT / RIGHT / BOUNCE
 *   A                  SAVE the last burst to the CSV   BACK  discard the last burst
 * All values below are also live on FTC Dashboard (Config -> ShotTableLogger).
 */
@Config
@TeleOp(name = "Shot Table Logger", group = "Testing")
public class ShotTableLogger extends CommandOpMode {

    // shooter (sent only when changed)
    public static double TEST_VEL = 1500;     // ticks/s
    public static double VEL_STEP = 25;
    public static double kP = GlobalsTele.Internal_kP;
    public static double kI = GlobalsTele.Internal_kI;
    public static double kD = GlobalsTele.Internal_kD;
    public static double kF = GlobalsTele.Internal_kF;

    // hood (sent only when changed)
    public static double HOOD_POS = GlobalsTele.HOOD_UP;
    public static double HOOD_STEP = 0.01;
    public static double HOOD_MIN = 0.0, HOOD_MAX = 1.0;   // set the safe hood range once measured

    // turret
    public static double NUDGE_STEP_DEG = 1;

    private static final String[] NOTES = {"OK", "OVER", "UNDER", "LEFT", "RIGHT", "BOUNCE"};
    private final File logFile = new File(AppUtil.ROOT_FOLDER, "shot_table.csv");

    private final RobotHardware robot = RobotHardware.getInstance();
    private IntakeSS intakeSS;
    private Follower follower;
    private Telemetry tele;

    private enum Mode { IDLE, INTAKING, SHOOTING }
    private Mode mode = Mode.IDLE;
    private boolean shooterOn = false, autoAim = true, reversing = false;
    private double nudgeDeg = 0;

    // last values sent
    private double sentVel = Double.NaN, sentHood = Double.NaN, sentServo = Double.NaN;
    private double sentP = Double.NaN, sentI, sentD, sentF;
    private IntakeSS.INTAKE sentIntake = null;
    private IntakeSS.FEEDER sentFeeder = null;

    // live geometry
    private final AimSolver.Result aim = new AimSolver.Result();
    private boolean south = true;
    private double cellX, cellY, angleOff, turretDeg, servo;
    private double v1, v2;
    private boolean b1, b2, b3, b4, b5;

    // timers
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime fullTimer = new ElapsedTime();
    private final ElapsedTime clearTimer = new ElapsedTime();
    private boolean fullLast = false, clearLast = false;

    // last burst (snapshot at RB) + entry
    private String[] snap = null;          // pose / geometry / settings at the moment of RB
    private double minVelInBurst = Double.NaN;
    private int scored = 0, noteIdx = 0, rowsSaved = 0;
    private String status = "";

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();
        tele = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot.init(hardwareMap);
        intakeSS = new IntakeSS(robot);
        register(intakeSS);

        follower = Constants.create(hardwareMap);
        follower.setPose(corner(true));
        follower.update();

        while (opModeInInit()) {
            robot.readGamepads(gamepad1, gamepad2);
            if (robot.currentGamepad1.right_bumper) RobotHardware.setAlliance(RobotHardware.Alliance.RED);
            if (robot.currentGamepad1.left_bumper) RobotHardware.setAlliance(RobotHardware.Alliance.BLUE);
            tele.addLine("SHOT TABLE LOGGER - RB red / LB blue");
            tele.addData("Alliance", RobotHardware.getAlliance());
            tele.addLine("After START: push the robot into a corner and click a stick to set the pose.");
            tele.addData("Log file", logFile.getPath());
            tele.update();
        }
        follower.setPose(corner(true));
        follower.update();
        intakeSS.updateState(IntakeSS.FEEDLOCK.BLOCK);
        intakeSS.updateState(IntakeSS.DEPLOY.UP);
    }

    @Override
    public void run() {
        robot.clearBulkCache();
        robot.update();
        robot.readGamepads(gamepad1, gamepad2);
        super.run();
        Gamepad g1 = robot.currentGamepad1, p1 = robot.previousGamepad1;
        Gamepad g2 = robot.currentGamepad2, p2 = robot.previousGamepad2;

        b1 = blocked(robot.b1_intake); b2 = blocked(robot.b2_intake); b3 = blocked(robot.b3_feeder);
        b4 = blocked(robot.b4_feeder); b5 = blocked(robot.b5_feedlock);

        // ---------------- drive (robot centric, same signs as TeleOpV2) ----------------
        double fwd = dz(g1.left_stick_y), str = dz(g1.left_stick_x), turn = dz(g1.right_stick_x) * 0.6;
        follower.manual(ManualDrive.fieldCentric(-fwd, -str, -turn, 0));
        follower.update();
        if (pressed(g1.right_stick_button, p1.right_stick_button)) { follower.setPose(corner(true)); status = "pose: corner 1"; }
        if (pressed(g1.left_stick_button, p1.left_stick_button)) { follower.setPose(corner(false)); status = "pose: corner 2"; }

        // ---------------- gamepad 2: tuning ----------------
        if (pressed(g2.dpad_up, p2.dpad_up)) TEST_VEL += VEL_STEP;
        if (pressed(g2.dpad_down, p2.dpad_down)) TEST_VEL = Math.max(0, TEST_VEL - VEL_STEP);
        if (pressed(g2.dpad_right, p2.dpad_right)) HOOD_POS = Range.clip(HOOD_POS + HOOD_STEP, HOOD_MIN, HOOD_MAX);
        if (pressed(g2.dpad_left, p2.dpad_left)) HOOD_POS = Range.clip(HOOD_POS - HOOD_STEP, HOOD_MIN, HOOD_MAX);
        if (pressed(g2.right_bumper, p2.right_bumper)) nudgeDeg += NUDGE_STEP_DEG;
        if (pressed(g2.left_bumper, p2.left_bumper)) nudgeDeg -= NUDGE_STEP_DEG;
        if (pressed(g2.y, p2.y)) { autoAim = !autoAim; sentServo = Double.NaN; }
        if (pressed(g2.b, p2.b)) scored = (scored + 1) % 5;
        if (pressed(g2.x, p2.x)) noteIdx = (noteIdx + 1) % NOTES.length;
        if (pressed(g2.a, p2.a)) save();
        if (pressed(g2.back, p2.back)) { snap = null; status = "last burst discarded"; }

        // ---------------- gamepad 1: mechanisms ----------------
        if (pressed(g1.b, p1.b)) shooterOn = !shooterOn;
        if (pressed(g1.left_bumper, p1.left_bumper)) {
            if (mode == Mode.INTAKING) stopAll("intake stopped");
            else if (mode == Mode.IDLE) startIntake();
        }
        if (pressed(g1.right_bumper, p1.right_bumper)) {
            if (mode == Mode.SHOOTING) stopAll("shot stopped");
            else if (shooterOn && Math.abs(TEST_VEL - (v1 + v2) / 2) <= SHOOTER_READY_TOL) startShot();
            else status = shooterOn ? "RB ignored - shooter not at speed yet" : "RB ignored - shooter OFF (B)";
        }
        reversing = g1.x;
        if (pressed(g1.x, p1.x)) intakeSS.updateState(IntakeSS.FEEDLOCK.PASS);
        if (!g1.x && p1.x) intakeSS.updateState(mode == Mode.SHOOTING ? IntakeSS.FEEDLOCK.PASS : IntakeSS.FEEDLOCK.BLOCK);

        // ---------------- geometry + turret ----------------
        Pose pose = follower.pose();
        boolean red = RobotHardware.isRed();
        south = GlobalsHive.nearestIsSouth(pose.x(), pose.y());
        double[] cell = GlobalsHive.cell(red, south);
        cellX = cell[0]; cellY = cell[1];
        AimSolver.solve(pose.x(), pose.y(), pose.heading(), 0, 0, 0, cellX, cellY, false, aim);
        angleOff = GlobalsHive.angleOffOpening(aim.pivotX, aim.pivotY, cellX, cellY, south);
        turretDeg = autoAim ? AimSolver.clampDeg(AimSolver.to360(aim.aimDeg + nudgeDeg)) : 180;
        servo = Range.clip(TurretSS.degToPos(turretDeg), TURRET_SERVO_MIN, TURRET_SERVO_MAX);
        if (Double.isNaN(sentServo) || Math.abs(servo - sentServo) >= TURRET_WRITE_TOL) {
            robot.turret1.setPosition(servo);
            robot.turret2.setPosition(servo);
            sentServo = servo;
        }

        // ---------------- shooter + hood (send only on change) ----------------
        if (kP != sentP || kI != sentI || kD != sentD || kF != sentF) {
            PIDFCoefficients c = new PIDFCoefficients(kP, kI, kD, kF);
            robot.shooter1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, c);
            robot.shooter2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, c);
            sentP = kP; sentI = kI; sentD = kD; sentF = kF;
        }
        double vel = shooterOn ? TEST_VEL : 0;
        if (vel != sentVel) {
            robot.shooter1.setVelocity(vel);
            robot.shooter2.setVelocity(vel);
            sentVel = vel;
        }
        HOOD_POS = Range.clip(HOOD_POS, HOOD_MIN, HOOD_MAX);
        if (HOOD_POS != sentHood) { robot.hood.setPosition(HOOD_POS); sentHood = HOOD_POS; }
        v1 = robot.shooter1.getVelocity();
        v2 = robot.shooter2.getVelocity();

        // ---------------- cycle ----------------
        updateCycle();
        applyIntakeFeeder();
        if (mode == Mode.SHOOTING) {
            double v = (v1 + v2) / 2;
            minVelInBurst = Double.isNaN(minVelInBurst) ? v : Math.min(minVelInBurst, v);
        }

        addTelemetry(pose);
    }

    @Override
    public void reset() {
        robot.stopAll();
        follower.manual(0, 0, 0);
        follower.update();
        super.reset();
    }

    // =====================================================================================
    //                                      CYCLE
    // =====================================================================================

    private void startIntake() {
        intakeSS.updateState(IntakeSS.FEEDLOCK.BLOCK);
        intakeSS.updateState(IntakeSS.DEPLOY.DOWN);
        setMode(Mode.INTAKING);
        status = "intaking";
    }

    private void startShot() {
        snap = snapshot();
        minVelInBurst = Double.NaN;
        scored = 0;
        noteIdx = 0;
        intakeSS.updateState(IntakeSS.FEEDLOCK.PASS);
        setMode(Mode.SHOOTING);
        status = "shooting - then enter the result (GP2 B count, X note) and SAVE (GP2 A)";
    }

    private void stopAll(String why) {
        intakeSS.updateState(IntakeSS.FEEDLOCK.BLOCK);
        intakeSS.updateState(IntakeSS.DEPLOY.UP);
        setMode(Mode.IDLE);
        status = why;
    }

    private void setMode(Mode m) {
        mode = m;
        stateTimer.reset();
    }

    private void updateCycle() {
        boolean full = b1 && b2 && b3 && (b4 || b5);
        boolean clear = !b1 && !b2 && !b3 && !b4 && !b5;
        if (full && !fullLast) fullTimer.reset();
        if (clear && !clearLast) clearTimer.reset();
        fullLast = full;
        clearLast = clear;
        if (reversing) return;

        if (mode == Mode.INTAKING && full && fullTimer.seconds() >= ALL_BROKEN_S) {
            stopAll("FULL - ready to shoot");
            gamepad1.rumble(300);
        }
        if (mode == Mode.SHOOTING) {
            boolean feeding = stateTimer.seconds() >= FEED_DELAY_S;
            boolean empty = feeding && clear && clearTimer.seconds() >= CLEAR_S;
            if (empty || stateTimer.seconds() >= SHOT_MAX_S) {
                stopAll("burst done - enter result (GP2 B / X) and SAVE (GP2 A)");
            }
        }
    }

    private void applyIntakeFeeder() {
        IntakeSS.INTAKE wi;
        IntakeSS.FEEDER wf;
        if (reversing) {
            wi = IntakeSS.INTAKE.REVERSE;
            wf = IntakeSS.FEEDER.REVERSE;
        } else if (mode == Mode.INTAKING) {
            wi = IntakeSS.INTAKE.ON;
            wf = (b3 && b4) ? IntakeSS.FEEDER.OFF : IntakeSS.FEEDER.ON;
        } else if (mode == Mode.SHOOTING && stateTimer.seconds() >= FEED_DELAY_S) {
            wi = IntakeSS.INTAKE.SLOW;
            wf = IntakeSS.FEEDER.SLOW;
        } else {
            wi = IntakeSS.INTAKE.OFF;
            wf = IntakeSS.FEEDER.OFF;
        }
        if (wi != sentIntake) { intakeSS.updateState(wi); sentIntake = wi; }
        if (wf != sentFeeder) { intakeSS.updateState(wf); sentFeeder = wf; }
    }

    // =====================================================================================
    //                                      LOGGING
    // =====================================================================================

    private static final String HEADER = "time,alliance,cell,robot_x,robot_y,robot_h_deg,pivot_x,pivot_y,cell_x,cell_y,"
            + "dx,dy,dist_in,angle_off_opening_deg,turret_deg,turret_servo,nudge_deg,target_vel,vel_at_shot,"
            + "min_vel_in_burst,hood_pos,kP,kI,kD,kF,battery_v,exit_z_in,aim_z_in,scored_of_4,note";

    /** Everything known at the moment RB is pressed (the result is added on SAVE). */
    private String[] snapshot() {
        Pose p = follower.pose();
        return new String[]{
                new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date()),
                RobotHardware.isRed() ? "RED" : "BLUE",
                south ? "SOUTH" : "NORTH",
                f(p.x()), f(p.y()), f(AimSolver.wrapDeg(Math.toDegrees(p.heading()))),
                f(aim.pivotX), f(aim.pivotY), f(cellX), f(cellY),
                f(cellX - aim.pivotX), f(cellY - aim.pivotY), f(aim.realDist), f(angleOff),
                f(turretDeg), String.format(Locale.US, "%.4f", servo), f(nudgeDeg),
                f(TEST_VEL), f((v1 + v2) / 2),
        };
    }

    private void save() {
        if (snap == null) { status = "nothing to save - shoot a burst first (RB)"; return; }
        boolean newFile = !logFile.exists();
        try (PrintWriter out = new PrintWriter(new FileWriter(logFile, true))) {
            if (newFile) out.println(HEADER);
            StringBuilder row = new StringBuilder(String.join(",", snap));
            row.append(',').append(f(minVelInBurst))
                    .append(',').append(String.format(Locale.US, "%.4f", HOOD_POS))
                    .append(',').append(f(kP)).append(',').append(f(kI)).append(',').append(f(kD)).append(',').append(f(kF))
                    .append(',').append(f(robot.voltage))
                    .append(',').append(f(GlobalsHive.SHOOTER_EXIT_Z_IN)).append(',').append(f(GlobalsHive.AIM_Z_IN))
                    .append(',').append(scored).append(',').append(NOTES[noteIdx]);
            out.println(row);
            rowsSaved++;
            status = "SAVED row " + rowsSaved + " (" + scored + "/4 " + NOTES[noteIdx] + ")";
            snap = null;
        } catch (IOException e) {
            status = "NOT SAVED: " + e.getMessage();
        }
    }

    private static String f(double v) {
        return String.format(Locale.US, "%.2f", v);
    }

    // =====================================================================================
    //                                      TELEMETRY / HELPERS
    // =====================================================================================

    private void addTelemetry(Pose p) {
        tele.addLine("=== SHOT TABLE LOGGER ===  " + status);
        tele.addData("Mode", "%s%s   shooter %s", mode, reversing ? " (REVERSE)" : "", shooterOn ? "ON" : "OFF");
        tele.addData("Pose", "x %.1f  y %.1f  h %.1f deg", p.x(), p.y(), AimSolver.wrapDeg(Math.toDegrees(p.heading())));
        tele.addData("Target", "%s hive %s end (%.2f, %.2f)", RobotHardware.isRed() ? "RED" : "BLUE",
                south ? "SOUTH" : "NORTH", cellX, cellY);
        tele.addData("dx / dy", "%.1f / %.1f in", cellX - aim.pivotX, cellY - aim.pivotY);
        tele.addData("DISTANCE (pivot -> cell)", "%.1f in", aim.realDist);
        tele.addData("Angle off opening", "%.0f deg  (0 = straight in, 90 = from the side)", angleOff);
        tele.addData("Turret", "%s  %.1f deg  servo %.3f  nudge %+.0f", autoAim ? "AUTO" : "BACK", turretDeg, servo, nudgeDeg);
        tele.addLine();
        tele.addData("TEST_VEL (GP2 DPAD U/D)", "%.0f", TEST_VEL);
        tele.addData("v1 / v2", "%.0f / %.0f   (ready: |err| <= %.0f)", v1, v2, SHOOTER_READY_TOL);
        tele.addData("HOOD_POS (GP2 DPAD L/R)", "%.3f", HOOD_POS);
        tele.addData("PIDF", "%.2f / %.2f / %.2f / %.2f", kP, kI, kD, kF);
        tele.addData("Battery", "%.2f V", robot.voltage);
        tele.addLine();
        tele.addData("Last burst", snap == null ? "-" : String.format(Locale.US, "waiting: %d/4 %s (GP2 B/X, A save)",
                scored, NOTES[noteIdx]));
        tele.addData("Min speed in burst", Double.isNaN(minVelInBurst) ? "-" : String.format(Locale.US, "%.0f", minVelInBurst));
        tele.addData("Rows saved", "%d  -> %s", rowsSaved, logFile.getPath());
        tele.addData("b1 b2 | b3 b4 | b5", "%s %s | %s %s | %s", bm(b1), bm(b2), bm(b3), bm(b4), bm(b5));
        tele.update();
    }

    /** V2-size corner poses: robot BACK against the side wall, side against the end wall, facing along x. */
    private Pose corner(boolean one) {
        double hl = GlobalsSotm.ROBOT_LENGTH_IN / 2, hw = GlobalsSotm.ROBOT_WIDTH_IN / 2, F = 141.5;
        if (RobotHardware.isRed()) {
            return new Pose(hl, one ? hw : F - hw, 0);
        }
        return new Pose(F - hl, one ? F - hw : hw, Math.PI);
    }

    private static double dz(double v) {
        return Math.abs(v) < 0.05 ? 0 : v;
    }

    private static String bm(boolean b) {
        return b ? "X" : "-";
    }
}
