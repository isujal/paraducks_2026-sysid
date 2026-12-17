package org.firstinspires.ftc.teamcode.testcodes.ShooterSS;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.Internal_kD;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.Internal_kF;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.Internal_kI;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.Internal_kP;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.SHOOTER_READY_TOL;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.SHOOTER_SLOW_VEL;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.SHOOTER_VELOCITY;
import static org.firstinspires.ftc.teamcode.hardware.RobotHardware.pressed;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.newsubsystems.ShooterSS;

/*
 * Shooter test: shooter1 + shooter2 ALWAYS together. All on GAMEPAD 1.
 *
 * X (init or run)  cycle mode: DIRECT -> INCREMENT -> VELOCITY. Changing mode STOPS the shooter.
 *
 *            DIRECT    INCREMENT      VELOCITY (hub PIDF, ticks/s)
 * Y          +1.0      +POWER_STEP    +VEL_STEP
 * A          -1.0      -POWER_STEP    -VEL_STEP
 * B          stop      stop           0
 * DPAD UP    -         -              SHOOTER_VELOCITY  (ON preset, FOLLOWS Dashboard edits)
 * DPAD DOWN  -         -              SHOOTER_SLOW_VEL  (IDLE preset, FOLLOWS Dashboard edits)
 *   (Y / A / B leave the preset: the target is then manual again)
 * BACK       reset current peaks
 *
 * Power modes run the motors RUN_WITHOUT_ENCODER (true power; in RUN_USING_ENCODER the hub
 * would turn setPower into a speed request). VELOCITY mode switches back to RUN_USING_ENCODER
 * and uses setVelocity, with ShooterSS.periodic() sending the voltage-compensated PIDF:
 * edit Internal_kP/I/D/F in Dashboard (GlobalsTele) and it is re-sent on the next loop.
 *
 * Dashboard graph: target, v1, v2, velocity, error, shooter1_A, shooter2_A.
 */
@Config
@TeleOp(name = "Shooter Test", group = "Testing")
public class ShooterTest extends CommandOpMode {

    public static double POWER_STEP = 0.1;
    public static double VEL_STEP = 100;      // ticks/s
    public static double MAX_VEL = 2800;      // ticks/s clip - TODO set from your motor (6000 rpm x 28 ticks = 2800)

    private enum Mode { DIRECT, INCREMENT, VELOCITY }

    private final RobotHardware robot = RobotHardware.getInstance();
    private ShooterSS shooter;
    private Telemetry tele;

    private Mode mode = Mode.DIRECT;
    private double power = 0, target = 0;
    private double sent = Double.NaN;          // last power or velocity sent (NaN = force write)
    private int preset = 0;                    // 0 manual, 1 follow SHOOTER_VELOCITY, 2 follow SHOOTER_SLOW_VEL
    private double peak1 = 0, peak2 = 0;

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();
        tele = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot.init(hardwareMap);
        shooter = new ShooterSS(robot);
        register(shooter);          // periodic(): reads v1/v2 + re-sends PIDF when needed

        while (opModeInInit()) {
            robot.readGamepads(gamepad1, gamepad2);
            if (pressed(robot.currentGamepad1.x, robot.previousGamepad1.x)) mode = next(mode);

            tele.addLine("=== SHOOTER TEST ===  X = change mode");
            tele.addData("Mode", modeName());
            addControls();
            tele.update();
        }
        applyRunMode();
    }

    @Override
    public void run() {
        robot.clearBulkCache();
        robot.update();
        robot.readGamepads(gamepad1, gamepad2);
        super.run();

        Gamepad cur = robot.currentGamepad1, prev = robot.previousGamepad1;

        if (pressed(cur.x, prev.x)) {
            mode = next(mode);
            power = 0;
            target = 0;
            preset = 0;
            applyRunMode();
        }
        if (pressed(cur.back, prev.back)) peak1 = peak2 = 0;

        boolean up = pressed(cur.y, prev.y), down = pressed(cur.a, prev.a), stop = pressed(cur.b, prev.b);

        if (mode == Mode.VELOCITY) {
            if (up || down || stop) preset = 0;
            if (up) target += VEL_STEP;
            if (down) target -= VEL_STEP;
            if (pressed(cur.dpad_up, prev.dpad_up)) preset = 1;
            if (pressed(cur.dpad_down, prev.dpad_down)) preset = 2;
            if (preset == 1) target = SHOOTER_VELOCITY;        // live: Dashboard edits apply next loop
            if (preset == 2) target = SHOOTER_SLOW_VEL;
            if (stop) target = 0;
            target = Range.clip(target, 0, MAX_VEL);
            if (target != sent) {
                robot.shooter1.setVelocity(target);
                robot.shooter2.setVelocity(target);
                sent = target;
            }
        } else {
            if (stop) power = 0;
            if (mode == Mode.INCREMENT) {
                if (up) power += POWER_STEP;
                if (down) power -= POWER_STEP;
            } else {
                if (up) power = 1.0;
                if (down) power = -1.0;
            }
            power = Math.round(Range.clip(power, -1, 1) * 100.0) / 100.0;
            if (power != sent) {
                robot.shooter1.setPower(power);
                robot.shooter2.setPower(power);
                sent = power;
            }
        }

        double a1 = robot.amps(robot.shooter1);
        double a2 = robot.amps(robot.shooter2);
        peak1 = Math.max(peak1, a1);
        peak2 = Math.max(peak2, a2);

        tele.addData("Mode", modeName());
        if (mode == Mode.VELOCITY) {
            tele.addData("target", target);
            tele.addData("error", target - shooter.velocity);
            tele.addData("ready (|err| < tol)", Math.abs(target - shooter.velocity) <= SHOOTER_READY_TOL && target > 0);
            tele.addData("target from", preset == 1 ? "SHOOTER_VELOCITY (live)" : preset == 2 ? "SHOOTER_SLOW_VEL (live)" : "manual");
            tele.addData("Globals kP/kI/kD/kF", "%.3f / %.3f / %.3f / %.3f",
                    Internal_kP, Internal_kI, Internal_kD, Internal_kF);
            tele.addData("sent F (volt comp)", shooter.sentF);
            tele.addData("hub1 PIDF (read back)", pidf(shooter.hubPIDF1));
            tele.addData("hub2 PIDF (read back)", pidf(shooter.hubPIDF2));
            tele.addData("PIDF sends", shooter.pidfSends);
        } else {
            tele.addData("power", power);
        }
        tele.addLine("=== VELOCITY (ticks/s) ===");
        tele.addData("v1", shooter.v1);
        tele.addData("v2", shooter.v2);
        tele.addData("velocity", shooter.velocity);
        tele.addLine("=== CURRENT (A) ===");
        tele.addData("shooter1_A", a1);
        tele.addData("shooter2_A", a2);
        tele.addData("peaks", "%.2f | %.2f", peak1, peak2);
        tele.addLine();
        tele.addData("Battery V", robot.voltage);
        tele.addData("Loop ms", robot.loopTimeMs);
        addControls();
        tele.update();
    }

    /** Stops both motors and sets the run mode for the current test mode. */
    private void applyRunMode() {
        DcMotor.RunMode runMode = mode == Mode.VELOCITY
                ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        robot.shooter1.setPower(0);
        robot.shooter2.setPower(0);
        robot.shooter1.setMode(runMode);
        robot.shooter2.setMode(runMode);
        sent = Double.NaN;
    }

    private static String pidf(com.qualcomm.robotcore.hardware.PIDFCoefficients c) {
        return c == null ? "-" : String.format("%.3f / %.3f / %.3f / %.3f", c.p, c.i, c.d, c.f);
    }

    private static Mode next(Mode m) {
        return Mode.values()[(m.ordinal() + 1) % Mode.values().length];
    }

    private String modeName() {
        switch (mode) {
            case INCREMENT: return "INCREMENT (+/-" + POWER_STEP + " power)";
            case VELOCITY:  return "VELOCITY (+/-" + VEL_STEP + " ticks/s)";
            default:        return "DIRECT (+/-1 power)";
        }
    }

    private void addControls() {
        tele.addLine("--- GAMEPAD 1 ---");
        tele.addLine("Y + | A - | B stop | X mode | BACK reset peaks");
        tele.addLine("VELOCITY only: DPAD UP = ON preset | DPAD DOWN = IDLE preset");
    }
}
