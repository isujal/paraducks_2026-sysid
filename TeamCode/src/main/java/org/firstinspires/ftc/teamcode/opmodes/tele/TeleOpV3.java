package org.firstinspires.ftc.teamcode.opmodes.tele;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.ALL_BROKEN_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.CLEAR_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.FEED_DELAY_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.SHOOTER_READY_TOL;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.SHOT_MAX_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.STRAFE_SPEED;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.TURN_SPEED;
import static org.firstinspires.ftc.teamcode.hardware.RobotHardware.blocked;
import static org.firstinspires.ftc.teamcode.hardware.RobotHardware.pressed;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.hardware.GlobalsSotm;
import org.firstinspires.ftc.teamcode.hardware.GlobalsTele;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.sequences.tele.InitSeq;
import org.firstinspires.ftc.teamcode.sequences.tele.IntakeSeq;
import org.firstinspires.ftc.teamcode.sequences.tele.ShootSeq;
import org.firstinspires.ftc.teamcode.newsubsystems.IntakeSS;
import org.firstinspires.ftc.teamcode.newsubsystems.ShooterSS;
import org.firstinspires.ftc.teamcode.newsubsystems.AimSolver;
import org.firstinspires.ftc.teamcode.newsubsystems.SotmShooterSS;
import org.firstinspires.ftc.teamcode.newsubsystems.SotmTurretSS;

import java.util.Locale;

/*
 * ============================== TELEOP V3 (CYCLES + TURRET + SHOOT ON THE MOVE) ==============================
 * = TeleOpV2 (same cycle, same buttons) + shoot on the move (SOTM). TeleOpV1 / V2 / TurretSS / ShooterSS unchanged:
 *   SotmTurretSS extends TurretSS, SotmShooterSS extends ShooterSS, math in AimSolver, values in GlobalsSotm.
 *
 * SOTM: the turret aims at a VIRTUAL goal = hive - pivot velocity * time of flight, from the pose predicted
 *   LATENCY_S ahead. Time of flight is a GUESS (TOF_BASE_S + d * TOF_PER_IN) * TOF_SCALE - tune TOF_SCALE.
 *   SOTM OFF (GP2 X) = exactly V2's tracking, to compare.
 * SHOOT GATE: RB only starts a shot when the shooter is READY and (SOTM on) the gate is OPEN:
 *   tracking on, not AT LIMIT, estimated turret error < AIM_TOL_DEG, speed < MAX_SPEED_IPS, turn < MAX_TURN_DPS.
 *   PAUSE_FEED_WHEN_GATE_CLOSED = true also pauses feeding mid-burst while the gate is closed.
 * SHOOTER SPEED (ON): USE_SPEED_TABLE -> speed table at the aim distance; otherwise GlobalsTele.SHOOTER_VELOCITY.
 *   (Building the table: use the ShotTableLogger OpMode, not this one.)
 * HIVE TARGETS (SOTM ON): GlobalsHive corrected cells, nearest end of our hive. SOTM OFF = V2 (GlobalsTele hives).
 * DASHBOARD FIELD: robot, turret pivot, real hive (green), virtual goal (orange), aim line, velocity, prediction.
 *
 * V2 hardware: feedLock = the flap, flowerRamp, intakeDeploy, 5 beams
 *   b1, b2 intake | b3, b4 feeder | b5 feedLock.   blocked = beam broken.
 *
 * THE CYCLE (same as V2)
 *   INTAKING   (LB, or by itself after a shot)  feedLock BLOCK, deploy DOWN, intake ON, feeder ON
 *     b4 || b5                       -> LOADING, shooter ON
 *   LOADING    intake ON, feeder ON - but feeder OFF while b3 && b4 (back ON if they clear)
 *     b1 && b2 && b3 && (b4 || b5) for ALL_BROKEN_S -> FULL
 *   FULL       intake + feeder OFF, deploy UP, rumble
 *   SHOOTING   (RB, READY + gate) feedLock PASS, after FEED_DELAY_S intake + feeder SLOW
 *     all 5 beams clear for CLEAR_S (or SHOT_MAX_S) -> shooter IDLE, next cycle (INTAKING, feedLock BLOCK)
 *   X HELD     reverse / flush: intake + feeder REVERSE, feedLock PASS, cycle paused.
 *
 * ---------------------------------- INIT (gamepad 1) ----------------------------------
 *   BACK   init sequence      X  robot / field centric      Y  current monitor      RB/LB  alliance RED / BLUE
 *
 * ---------------------------------- GAMEPAD 1 ----------------------------------
 *   Left stick drive, right stick x turn
 *   LB      intake ON / OFF (toggle a cycle)        RB   shoot (READY + gate) / stop the shot
 *   B       shooter ON / OFF                         X hold  reverse / flush
 *   Y       flowerRamp UP                            A    toggle: flowerRamp DOWN + deploy MID / flowerRamp UP + deploy UP
 *   BACK    everything OFF (init sequence, turret back, tracking OFF)
 *   DPAD UP turret tracking ON / OFF
 *   Right / left stick click  pose reset: corner 1 / corner 2 (GlobalsTele *_CORNER*_*)
 *
 * ---------------------------------- GAMEPAD 2 ----------------------------------
 *   B       pose reset: alliance START pose          A    reset peak currents (current monitor ON)
 *   DPAD LEFT / RIGHT   turret nudge + / - NUDGE_STEP_DEG     Y   nudge back to 0
 *   X       SOTM ON / OFF (OFF = V2 tracking)
 */
@Config
@TeleOp(name = "TeleOp V3 (Dont Run)", group = "TeleOp")
public class TeleOpV3 extends CommandOpMode {

    public static double NUDGE_STEP_DEG = 3;
    public static boolean TRACK_AT_START = true;
    public static double DASH_ROT_DEG = 0;   // rotate the Dashboard field drawing if it shows turned (try 90 / -90 / 180)

    public enum Cycle { IDLE, INTAKING, LOADING, FULL, SHOOTING }

    private final RobotHardware robot = RobotHardware.getInstance();
    private IntakeSS intakeSS;
    private SotmShooterSS shooterSS;
    private SotmTurretSS turretSS;
    private Follower follower;

    private Cycle cycle = Cycle.IDLE;
    private int cycleCount = 0;
    private boolean reversing = false;
    private boolean fieldCentric = true;
    private boolean currentMonitor = false;
    private boolean initDone = false;
    private boolean firstLoop = true;
    private String lastReset = "-";
    private String note = "";

    // wanted shooter state (sent only when it changes)
    private ShooterSS.SHOOTER shooterWant = ShooterSS.SHOOTER.OFF;

    // last values SENT - commands go out only when the wanted value differs
    private ShooterSS.SHOOTER sentShooter = null;
    private ShooterSS.HOOD sentHood = null;
    private IntakeSS.INTAKE sentIntake = null;
    private IntakeSS.FEEDER sentFeeder = null;

    // beams (true = broken)
    private boolean b1, b2, b3, b4, b5;

    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime fullTimer = new ElapsedTime();
    private final ElapsedTime clearTimer = new ElapsedTime();
    private boolean fullLast = false, clearLast = false;

    private double maxLoopMs = 0;

    // ---------------- SOTM ----------------
    private final AimSolver.Result still = new AimSolver.Result();   // no-motion aim (real distance)
    private double aimDist = 0;                                       // distance the shooter speed is taken from

    // ---------------- current monitor ----------------
    private static final double CURRENT_READ_MS = 100;
    private static final String[] MOTOR_NAMES = {"fl", "fr", "bl", "br", "intake", "feeder", "shooter1", "shooter2"};
    private final DcMotorEx[] currentMotors = new DcMotorEx[MOTOR_NAMES.length];
    private final double[] motorAmps = new double[MOTOR_NAMES.length];
    private final double[] motorPeakAmps = new double[MOTOR_NAMES.length];
    private double totalAmps = 0, totalPeakAmps = 0;
    private final ElapsedTime currentTimer = new ElapsedTime();

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();

        robot.init(hardwareMap);                    // bulk caching MANUAL
        intakeSS = new IntakeSS(robot);
        shooterSS = new SotmShooterSS(robot);
        turretSS = new SotmTurretSS(robot);
        register(intakeSS, shooterSS, turretSS);    // shooter periodic(): reads v1/v2, voltage-comp PIDF

        for (int i = 0; i < MOTOR_NAMES.length; i++) {
            currentMotors[i] = hardwareMap.get(DcMotorEx.class, MOTOR_NAMES[i]);
        }

        follower = Constants.create(hardwareMap);
        follower.setPose(startPoseText());          // final start pose is set again at START (alliance may change)
        follower.update();

        while (opModeInInit()) {
            robot.clearBulkCache();
            robot.update();                         // battery voltage for the shooter PIDF
            robot.readGamepads(gamepad1, gamepad2);
            CommandScheduler.getInstance().run();
            Gamepad g = robot.currentGamepad1, p = robot.previousGamepad1;

            if (pressed(g.back, p.back)) {
                runInitSeq();
                initDone = true;
            }
            if (pressed(g.x, p.x)) fieldCentric = !fieldCentric;
            if (pressed(g.y, p.y)) currentMonitor = !currentMonitor;
            if (g.right_bumper) RobotHardware.setAlliance(RobotHardware.Alliance.RED);
            if (g.left_bumper) RobotHardware.setAlliance(RobotHardware.Alliance.BLUE);

            telemetry.addLine("TeleOp V3 (shoot on the move)");
            telemetry.addData("Alliance (RB red / LB blue)", RobotHardware.getAlliance());
            Pose sp = startPoseText();
            telemetry.addData("Start pose", "%s  x %.1f  y %.1f  h %.0f deg", startSource(), sp.x(), sp.y(), Math.toDegrees(sp.heading()));
            telemetry.addData("Init sequence (BACK)", initDone ? "Initialized" : "not yet (runs at START)");
            telemetry.addData("Drive (X)", fieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");
            telemetry.addData("Current monitor (Y)", currentMonitor ? "ON" : "OFF");
            if (RobotHardware.currentPose == null || !GlobalsTele.USE_AUTO_END_POSE) {
                telemetry.addLine("No auto pose: put the robot on the alliance START pose (or reset at a corner after START)");
            }
            telemetry.update();
        }

        // ---------------- START: the real field pose ----------------
        Pose auto = GlobalsTele.USE_AUTO_END_POSE ? RobotHardware.currentPose : null;
        RobotHardware.currentPose = null;           // used once
        if (auto != null) {
            follower.setPose(auto);
            lastReset = "auto end pose";
        } else {
            follower.setPose(allianceStartPose());
            lastReset = "alliance start pose";
        }
        follower.update();
    }

    @Override
    public void run() {
        robot.clearBulkCache();
        robot.update();                             // loop time + battery voltage
        robot.readGamepads(gamepad1, gamepad2);
        if (!firstLoop && robot.loopTimeMs > maxLoopMs) maxLoopMs = robot.loopTimeMs;   // first loop always slow

        if (firstLoop) {
            firstLoop = false;
            if (!initDone) {
                runInitSeq();
                initDone = true;
            }
            turretSS.poseWasReset();
            turretSS.setTracking(TRACK_AT_START);
            turretSS.setSotm(GlobalsSotm.SOTM_AT_START);
            currentTimer.reset();
        }

        super.run();                                // scheduler: commands + subsystem periodic()

        Gamepad g1 = robot.currentGamepad1, p1 = robot.previousGamepad1;
        Gamepad g2 = robot.currentGamepad2, p2 = robot.previousGamepad2;

        // ---------------- Beams ----------------
        b1 = blocked(robot.b1_intake);
        b2 = blocked(robot.b2_intake);
        b3 = blocked(robot.b3_feeder);
        b4 = blocked(robot.b4_feeder);
        b5 = blocked(robot.b5_feedlock);

        // ---------------- Drive ----------------
        double forward = deadzone(g1.left_stick_y);
        double strafe = deadzone(g1.left_stick_x) * STRAFE_SPEED;
        double turn = deadzone(g1.right_stick_x) * TURN_SPEED;
        // field centric from the DRIVER's view: subtract the direction the alliance's drivers look along
        double driverRad = Math.toRadians(RobotHardware.isRed() ? GlobalsTele.RED_DRIVER_DEG : GlobalsTele.BLUE_DRIVER_DEG);
        double heading = fieldCentric ? follower.pose().heading() - driverRad : 0;
        // Pedro wants: strafe LEFT + and turn COUNTER-clockwise +, so strafe and turn are flipped
        follower.manual(ManualDrive.fieldCentric(-forward, -strafe, -turn, heading));
        follower.update();

        // ---------------- Pose resets ----------------
        if (pressed(g1.right_stick_button, p1.right_stick_button)) cornerReset(true);
        if (pressed(g1.left_stick_button, p1.left_stick_button)) cornerReset(false);
        if (pressed(g2.b, p2.b)) {
            follower.setPose(allianceStartPose());
            turretSS.poseWasReset();
            lastReset = "alliance start pose";
        }

        // ---------------- Turret: tracking (GP1 DPAD UP), nudge (GP2 DPAD L/R, Y reset) ----------------
        if (pressed(g1.dpad_up, p1.dpad_up)) turretSS.setTracking(!turretSS.tracking);
        if (pressed(g2.dpad_left, p2.dpad_left)) turretSS.nudgeDeg += NUDGE_STEP_DEG;
        if (pressed(g2.dpad_right, p2.dpad_right)) turretSS.nudgeDeg -= NUDGE_STEP_DEG;
        if (pressed(g2.y, p2.y)) turretSS.nudgeDeg = 0;
        if (pressed(g2.x, p2.x)) turretSS.setSotm(!turretSS.sotm);

        Pose pose = follower.pose();
        Velocity vel = follower.velocity();          // FIELD frame: vx, vy (in/s), omega (rad/s)
        turretSS.updateSotm(pose, vel, robot.loopTimeMs / 1000.0);
        AimSolver.solve(pose.x(), pose.y(), pose.heading(), 0, 0, 0, turretSS.goalX, turretSS.goalY, false, still);

        // ---------------- Shooter speed for ON ----------------
        aimDist = turretSS.sotm ? turretSS.aim.virtualDist : still.realDist;
        if (GlobalsSotm.USE_SPEED_TABLE) shooterSS.onTarget = AimSolver.tableVelocity(aimDist);
        else shooterSS.onTarget = Double.NaN;        // GlobalsTele.SHOOTER_VELOCITY

        // ---------------- Everything off (BACK) ----------------
        if (pressed(g1.back, p1.back)) {
            reversing = false;
            runInitSeq();
            setCycle(Cycle.IDLE);
        }

        // ---------------- Intake toggle (LB) ----------------
        if (pressed(g1.left_bumper, p1.left_bumper)) {
            if (cycle == Cycle.INTAKING || cycle == Cycle.LOADING) {
                toIdle();
            } else if (cycle != Cycle.SHOOTING) {
                startCycle();
            }
        }

        // ---------------- Shoot (RB) - only when READY ----------------
        if (pressed(g1.right_bumper, p1.right_bumper)) {
            if (cycle == Cycle.SHOOTING) {
                toIdle();
            } else if (shooterSS.isReadyToShoot() && (!turretSS.sotm || turretSS.gateOpen)) {
                schedule(ShootSeq.shotStart(intakeSS));
                setCycle(Cycle.SHOOTING);
            } else if (shooterSS.isReadyToShoot()) {
                note = "RB ignored - SOTM gate: " + turretSS.gateWhy;
            } else {
                note = shooterWant != ShooterSS.SHOOTER.ON
                        ? "RB ignored - shooter is not ON (press B)"
                        : String.format(Locale.US, "RB ignored - not ready (error %.0f > %.0f)",
                                shooterSS.target - shooterSS.velocity, SHOOTER_READY_TOL);
            }
        }

        // ---------------- Reverse / flush (X held): feedLock PASS while held ----------------
        reversing = g1.x;
        if (pressed(g1.x, p1.x)) {
            schedule(IntakeSeq.reverseStart(intakeSS));
        }
        if (!g1.x && p1.x) {   // released: flap back to what the cycle needs
            schedule(cycle == Cycle.SHOOTING ? ShootSeq.shotStart(intakeSS) : ShootSeq.shotEnd(intakeSS));
        }

        // ---------------- Shooter ON / OFF (B) ----------------
        if (pressed(g1.b, p1.b)) {
            if (shooterWant == ShooterSS.SHOOTER.ON) {
                shooterWant = ShooterSS.SHOOTER.OFF;
                if (cycle == Cycle.SHOOTING) toIdle();
            } else {
                shooterWant = ShooterSS.SHOOTER.ON;
            }
        }

        // ---------------- Flower ramp (Y up / A down) ----------------
        if (pressed(g1.y, p1.y)) schedule(intakeSS.flowerCommand(IntakeSS.FLOWER.UP));
        if (pressed(g1.a, p1.a)) {
            if (intakeSS.flower == IntakeSS.FLOWER.DOWN) {          // ramp is down -> put it up
                schedule(intakeSS.flowerCommand(IntakeSS.FLOWER.UP),
                        intakeSS.deployCommand(IntakeSS.DEPLOY.UP));
            } else {                                                 // ramp is up (or MID) -> put it down
                schedule(intakeSS.flowerCommand(IntakeSS.FLOWER.DOWN),
                        intakeSS.deployCommand(IntakeSS.DEPLOY.MID));
            }
        }
        // ---------------- Peak current reset (gamepad 2 A) ----------------
        if (currentMonitor && pressed(g2.a, p2.a)) resetPeakCurrents();

        // ---------------- Cycle (beams) ----------------
        updateBeamTimers();
        updateCycle();

        // ---------------- Send only on change ----------------
        applyShooterHood();
        applyIntakeFeeder();

        readMotorCurrents();
        addTelemetry();
        sendDashboardGraphs();
    }

    @Override
    public void reset() {
        // OpMode stopped: everything off
        intakeSS.stop();
        shooterSS.stop();
        follower.manual(0, 0, 0);
        follower.update();
        super.reset();
    }

    // =====================================================================================
    //                                       CYCLE
    // =====================================================================================

    private void runInitSeq() {
        schedule(InitSeq.initSeq(intakeSS, shooterSS, turretSS));
        shooterWant = ShooterSS.SHOOTER.OFF;
        // the init sequence already sent these
        sentShooter = ShooterSS.SHOOTER.OFF;
        sentHood = ShooterSS.HOOD.INIT;
        sentIntake = IntakeSS.INTAKE.OFF;
        sentFeeder = IntakeSS.FEEDER.OFF;
    }

    private void startCycle() {
        schedule(IntakeSeq.startCycle(intakeSS));   // feedLock BLOCK, deploy DOWN
        cycleCount++;
        setCycle(Cycle.INTAKING);
    }

    private void toIdle() {
        schedule(IntakeSeq.stop(intakeSS));         // feedLock BLOCK, deploy UP
        setCycle(Cycle.IDLE);
    }

    private void setCycle(Cycle next) {
        cycle = next;
        stateTimer.reset();
        note = "";
    }

    private boolean fullCondition() {
        return b1 && b2 && b3 && (b4 || b5);
    }

    private void updateBeamTimers() {
        boolean full = fullCondition();
        boolean clear = !b1 && !b2 && !b3 && !b4 && !b5;
        if (full && !fullLast) fullTimer.reset();
        if (clear && !clearLast) clearTimer.reset();
        fullLast = full;
        clearLast = clear;
    }

    private void updateCycle() {
        if (reversing) return;   // X held: the cycle waits

        switch (cycle) {
            case INTAKING:
                if (b4 || b5) {
                    shooterWant = ShooterSS.SHOOTER.ON;   // once per cycle - B can still turn it off after
                    setCycle(Cycle.LOADING);
                }
                break;

            case LOADING:
                if (fullLast && fullTimer.seconds() >= ALL_BROKEN_S) {
                    schedule(IntakeSeq.intakeUp(intakeSS));
                    gamepad1.rumble(300);
                    setCycle(Cycle.FULL);
                }
                break;

            case SHOOTING: {
                boolean feeding = stateTimer.seconds() >= FEED_DELAY_S;
                boolean empty = feeding && clearLast && clearTimer.seconds() >= CLEAR_S;
                boolean timeout = stateTimer.seconds() >= SHOT_MAX_S;
                if (empty || timeout) {
                    if (shooterWant == ShooterSS.SHOOTER.ON) shooterWant = ShooterSS.SHOOTER.IDLE;
                    startCycle();                          // feedLock BLOCK, deploy DOWN, intaking again
                }
                break;
            }

            default:
                break;
        }
    }

    /** Shooter + hood: sent only when the wanted state differs from the last one sent. */
    private void applyShooterHood() {
        if (shooterWant != sentShooter) {
            shooterSS.updateState(shooterWant);
            sentShooter = shooterWant;
        }
        ShooterSS.HOOD hoodWant = shooterWant == ShooterSS.SHOOTER.ON ? ShooterSS.HOOD.UP : ShooterSS.HOOD.INIT;
        if (hoodWant != sentHood) {
            shooterSS.updateState(hoodWant);
            sentHood = hoodWant;
        }
    }

    /** Works out what intake + feeder should do now and sends them only when it changes. */
    private void applyIntakeFeeder() {
        IntakeSS.INTAKE wantIntake;
        IntakeSS.FEEDER wantFeeder;

        if (reversing) {
            wantIntake = IntakeSS.INTAKE.REVERSE;
            wantFeeder = IntakeSS.FEEDER.REVERSE;
        } else {
            switch (cycle) {
                case INTAKING:
                    wantIntake = IntakeSS.INTAKE.ON;
                    wantFeeder = IntakeSS.FEEDER.ON;
                    break;
                case LOADING:   // feeder stops while b3 + b4 are broken, intake keeps running until FULL
                    wantIntake = IntakeSS.INTAKE.ON;
                    wantFeeder = (b3 && b4) ? IntakeSS.FEEDER.OFF : IntakeSS.FEEDER.ON;
                    break;
                case SHOOTING: {
                    boolean feeding = stateTimer.seconds() >= FEED_DELAY_S
                            && (!GlobalsSotm.PAUSE_FEED_WHEN_GATE_CLOSED || !turretSS.sotm || turretSS.gateOpen);
                    wantIntake = feeding ? IntakeSS.INTAKE.SLOW : IntakeSS.INTAKE.OFF;
                    wantFeeder = feeding ? IntakeSS.FEEDER.SLOW : IntakeSS.FEEDER.OFF;
                    break;
                }
                default:   // IDLE, FULL
                    wantIntake = IntakeSS.INTAKE.OFF;
                    wantFeeder = IntakeSS.FEEDER.OFF;
                    break;
            }
        }

        if (wantIntake != sentIntake) {
            intakeSS.updateState(wantIntake);
            sentIntake = wantIntake;
        }
        if (wantFeeder != sentFeeder) {
            intakeSS.updateState(wantFeeder);
            sentFeeder = wantFeeder;
        }
    }

    private String nextStepText() {
        switch (cycle) {
            case IDLE:     return "LB = start intaking";
            case INTAKING: return "waiting for b4 or b5 (shooter starts)";
            case LOADING:  return "waiting for b1 + b2 + b3 + (b4 or b5)";
            case FULL:     return shooterSS.isReadyToShoot() ? "RB = shoot" : "waiting for shooter READY (B if it is off)";
            case SHOOTING: return stateTimer.seconds() < FEED_DELAY_S ? "flap opening" : "feeding - waiting for all beams clear";
            default:       return "";
        }
    }

    // =====================================================================================
    //                                      TELEMETRY
    // =====================================================================================

    private void addTelemetry() {
        telemetry.addData("Loop ms / max", "%.1f / %.1f", robot.loopTimeMs, maxLoopMs);
        telemetry.addLine("------------------------------");
        telemetry.addData("Cycle", "%s%s  (#%d, %.1f s)", cycle, reversing ? " - REVERSE (X)" : "",
                cycleCount, stateTimer.seconds());
        telemetry.addData("Next", nextStepText());
        if (!note.isEmpty()) telemetry.addLine(note);
        telemetry.addData("Shooter", "%s  READY %s", shooterSS.shooter, shooterSS.isReadyToShoot());
        telemetry.addData("Flywheel", "target %.0f | actual %.0f | error %.0f (tol %.0f)",
                shooterSS.target, shooterSS.velocity, shooterSS.target - shooterSS.velocity, SHOOTER_READY_TOL);
        telemetry.addData("  v1 / v2", "%.0f / %.0f", shooterSS.v1, shooterSS.v2);
        telemetry.addData("Hood", shooterSS.hood);
        telemetry.addData("Turret", "%s  %s hive  %.1f in  aim %.1f deg  sent %.1f deg (servo %.3f)%s",
                turretSS.tracking ? "TRACKING" : "BACK (fixed)", turretSS.activeHive, turretSS.distance,
                turretSS.wantedDeg, turretSS.commandedDeg, turretSS.servoPos,
                turretSS.atLimit ? "  AT LIMIT" : "");
        telemetry.addData("Turret nudge (GP2 dpad L/R, Y = 0)", "%+.1f deg", turretSS.nudgeDeg);
        if (turretSS.badPose) telemetry.addLine("Turret: bad pose reading - holding last position");
        telemetry.addData("SOTM (GP2 X)", "%s   gate %s", turretSS.sotm ? "ON" : "OFF (V2 tracking)", turretSS.gateWhy);
        telemetry.addData("  speed / turn", "%.0f in/s  %.0f deg/s", turretSS.speed, Math.toDegrees(turretSS.omega));
        telemetry.addData("  dist real / virtual", "%.1f / %.1f in   tof %.2f s   lead %+.1f deg",
                still.realDist, turretSS.aim.virtualDist, turretSS.aim.tof, turretSS.aim.leadDeg);
        telemetry.addData("  turret est / err", "%.1f deg / %.1f deg", turretSS.estDeg, turretSS.aimErrDeg);
        telemetry.addData("Shooter ON speed", "%s  %.0f  (aim dist %.1f in)",
                GlobalsSotm.USE_SPEED_TABLE ? "speed table" : "SHOOTER_VELOCITY",
                Double.isNaN(shooterSS.onTarget) ? GlobalsTele.SHOOTER_VELOCITY : shooterSS.onTarget, aimDist);
        telemetry.addLine();
        telemetry.addData("b1 b2 | b3 b4 | b5", "%s %s | %s %s | %s", beam(b1), beam(b2), beam(b3), beam(b4), beam(b5));
        telemetry.addData("Intake / Feeder", "%s %.2f / %s %.2f",
                intakeSS.intake, intakeSS.intakePower, intakeSS.feeder, intakeSS.feederPower);
        telemetry.addData("FeedLock / Deploy / Flower", "%s / %s / %s", intakeSS.feedLock, intakeSS.deploy, intakeSS.flower);
        telemetry.addData("Drive", fieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");
        Pose pose = follower.pose();
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f deg   (%s, last reset: %s)", pose.x(), pose.y(),
                Math.toDegrees(Math.atan2(Math.sin(pose.heading()), Math.cos(pose.heading()))),
                RobotHardware.getAlliance(), lastReset);
        telemetry.addData("Battery V", "%.2f", robot.voltage);
        if (currentMonitor) {
            telemetry.addLine("------ Current (A) live / peak   (GP2 A = reset) ------");
            for (int i = 0; i < MOTOR_NAMES.length; i++) {
                telemetry.addData(MOTOR_NAMES[i], "%5.2f / %5.2f", motorAmps[i], motorPeakAmps[i]);
            }
            telemetry.addData("TOTAL", "%5.2f / %5.2f", totalAmps, totalPeakAmps);
        }
        telemetry.update();
    }

    /** Numbers for FTC Dashboard graphs (true / false sent as 1 / 0). */
    private void sendDashboardGraphs() {
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("cycle state", cycle.ordinal());   // 0 IDLE 1 INTAKING 2 LOADING 3 FULL 4 SHOOTING
        packet.put("flywheel target vel", shooterSS.target);
        packet.put("flywheel actual vel", shooterSS.velocity);
        packet.put("shooter1 vel", shooterSS.v1);
        packet.put("shooter2 vel", shooterSS.v2);
        packet.put("b1", b1 ? 1 : 0);
        packet.put("b2", b2 ? 1 : 0);
        packet.put("b3", b3 ? 1 : 0);
        packet.put("b4", b4 ? 1 : 0);
        packet.put("b5", b5 ? 1 : 0);
        packet.put("feedLock pass", intakeSS.feedLock == IntakeSS.FEEDLOCK.PASS ? 1 : 0);
        packet.put("intake power", intakeSS.intakePower);
        packet.put("feeder power", intakeSS.feederPower);
        if (currentMonitor) {
            for (int i = 0; i < MOTOR_NAMES.length; i++) packet.put("current " + MOTOR_NAMES[i], motorAmps[i]);
            packet.put("current total", totalAmps);
        }
        packet.put("turret wanted deg", turretSS.wantedDeg);
        packet.put("turret commanded deg", turretSS.commandedDeg);
        packet.put("hive distance", turretSS.distance);
        packet.put("loop ms", robot.loopTimeMs);
        packet.put("sotm speed", turretSS.speed);
        packet.put("sotm lead deg", turretSS.aim.leadDeg);
        packet.put("sotm tof", turretSS.aim.tof);
        packet.put("sotm virtual dist", turretSS.aim.virtualDist);
        packet.put("sotm turret err", turretSS.aimErrDeg);
        packet.put("sotm gate", turretSS.gateOpen ? 1 : 0);
        drawField(packet.fieldOverlay());
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    // =====================================================================================
    //                                  DASHBOARD FIELD
    // =====================================================================================

    /** Pedro field (0..141.5, origin bottom-left) -> Dashboard field (origin centre), rotated DASH_ROT_DEG. */
    private double[] dash(double x, double y) {
        double cx = x - 70.75, cy = y - 70.75;
        double r = Math.toRadians(DASH_ROT_DEG), c = Math.cos(r), s = Math.sin(r);
        return new double[]{cx * c - cy * s, cx * s + cy * c};
    }

    private void line(Canvas cv, double x1, double y1, double x2, double y2) {
        double[] a = dash(x1, y1), b = dash(x2, y2);
        cv.strokeLine(a[0], a[1], b[0], b[1]);
    }

    private void circle(Canvas cv, double x, double y, double r) {
        double[] a = dash(x, y);
        cv.strokeCircle(a[0], a[1], r);
    }

    private void drawField(Canvas cv) {
        Pose p = follower.pose();
        double h = p.heading(), c = Math.cos(h), s = Math.sin(h);
        double hl = GlobalsSotm.ROBOT_LENGTH_IN / 2, hw = GlobalsSotm.ROBOT_WIDTH_IN / 2;
        double[][] corners = {{hl, hw}, {-hl, hw}, {-hl, -hw}, {hl, -hw}, {hl, hw}};

        // robot outline + heading
        cv.setStrokeWidth(1);
        cv.setStroke("#3F51B5");
        for (int i = 0; i < 4; i++) {
            double ax = p.x() + corners[i][0] * c - corners[i][1] * s, ay = p.y() + corners[i][0] * s + corners[i][1] * c;
            double bx = p.x() + corners[i + 1][0] * c - corners[i + 1][1] * s, by = p.y() + corners[i + 1][0] * s + corners[i + 1][1] * c;
            line(cv, ax, ay, bx, by);
        }
        line(cv, p.x(), p.y(), p.x() + hl * c, p.y() + hl * s);

        // velocity (1 s of travel) + predicted pose
        cv.setStroke("#9C27B0");
        line(cv, p.x(), p.y(), p.x() + turretSS.vx, p.y() + turretSS.vy);
        circle(cv, turretSS.aim.predX, turretSS.aim.predY, 1.5);

        // real hive (green), virtual goal (orange)
        cv.setStroke("#4CAF50");
        circle(cv, turretSS.goalX, turretSS.goalY, 4);
        if (turretSS.sotm) {
            cv.setStroke("#FF9800");
            circle(cv, turretSS.aim.virtualX, turretSS.aim.virtualY, 3);
            line(cv, turretSS.goalX, turretSS.goalY, turretSS.aim.virtualX, turretSS.aim.virtualY);
        }

        // turret: pivot + commanded direction (red = gate closed, green = open)
        double px = turretSS.sotm ? turretSS.aim.pivotX : still.pivotX;
        double py = turretSS.sotm ? turretSS.aim.pivotY : still.pivotY;
        double th = (turretSS.sotm ? turretSS.aim.predH : h) + Math.toRadians(turretSS.commandedDeg);
        double len = turretSS.sotm ? turretSS.aim.virtualDist : still.realDist;
        cv.setStroke(turretSS.gateOpen ? "#00C853" : "#F44336");
        circle(cv, px, py, 1.5);
        line(cv, px, py, px + len * Math.cos(th), py + len * Math.sin(th));
    }

    // =====================================================================================
    //                                      HELPERS
    // =====================================================================================

    private Pose allianceStartPose() {
        return RobotHardware.isRed()
                ? new Pose(GlobalsTele.RED_START_X, GlobalsTele.RED_START_Y, Math.toRadians(GlobalsTele.RED_START_H))
                : new Pose(GlobalsTele.BLUE_START_X, GlobalsTele.BLUE_START_Y, Math.toRadians(GlobalsTele.BLUE_START_H));
    }

    /** What START will use (for the INIT screen) - does not use up the saved auto pose. */
    private Pose startPoseText() {
        if (GlobalsTele.USE_AUTO_END_POSE && RobotHardware.currentPose != null) return RobotHardware.currentPose;
        return allianceStartPose();
    }

    private String startSource() {
        return GlobalsTele.USE_AUTO_END_POSE && RobotHardware.currentPose != null ? "AUTO END" : "ALLIANCE START";
    }

    /** Sets the pose to one of the current alliance's two corners. corner1 = right stick, corner2 = left stick. */
    private void cornerReset(boolean corner1) {
        boolean red = RobotHardware.isRed();
        double x, y, h;
        if (red) {
            x = corner1 ? GlobalsTele.RED_CORNER1_X : GlobalsTele.RED_CORNER2_X;
            y = corner1 ? GlobalsTele.RED_CORNER1_Y : GlobalsTele.RED_CORNER2_Y;
            h = corner1 ? GlobalsTele.RED_CORNER1_H : GlobalsTele.RED_CORNER2_H;
        } else {
            x = corner1 ? GlobalsTele.BLUE_CORNER1_X : GlobalsTele.BLUE_CORNER2_X;
            y = corner1 ? GlobalsTele.BLUE_CORNER1_Y : GlobalsTele.BLUE_CORNER2_Y;
            h = corner1 ? GlobalsTele.BLUE_CORNER1_H : GlobalsTele.BLUE_CORNER2_H;
        }
        follower.setPose(new Pose(x, y, Math.toRadians(h)));
        turretSS.poseWasReset();
        lastReset = String.format(Locale.US, "%s corner %d (%.1f, %.1f, %.0f)", red ? "RED" : "BLUE", corner1 ? 1 : 2, x, y, h);
    }

    private static double deadzone(double value) {
        return Math.abs(value) < 0.05 ? 0 : value;
    }

    private static String beam(boolean broken) {
        return broken ? "X" : "-";
    }

    private void readMotorCurrents() {
        if (!currentMonitor) return;
        if (currentTimer.milliseconds() < CURRENT_READ_MS) return;
        currentTimer.reset();
        totalAmps = 0;
        for (int i = 0; i < currentMotors.length; i++) {
            motorAmps[i] = currentMotors[i].getCurrent(CurrentUnit.AMPS);
            motorPeakAmps[i] = Math.max(motorPeakAmps[i], motorAmps[i]);
            totalAmps += motorAmps[i];
        }
        totalPeakAmps = Math.max(totalPeakAmps, totalAmps);
    }

    private void resetPeakCurrents() {
        for (int i = 0; i < motorPeakAmps.length; i++) motorPeakAmps[i] = 0;
        totalPeakAmps = 0;
    }
}
