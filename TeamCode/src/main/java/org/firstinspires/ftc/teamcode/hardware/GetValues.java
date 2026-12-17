package org.firstinspires.ftc.teamcode.hardware;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.FEEDLOCK_BLOCK;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.FLOWERRAMP_UP;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.HOOD_INIT;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.INTAKEDEPLOY_UP;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.TURRET_BACK;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/*
 * Servo position finder (like GitHub BioBuzz get_values). All on GAMEPAD 1, HOLD to move.
 *
 *   DPAD UP / DOWN      hood          + / -
 *   DPAD LEFT / RIGHT   feedLock      + / -
 *   A / B               intakeDeploy  + / -
 *   X / Y               flowerRamp    + / -
 *   LB / RB             turret1 + turret2 (same position)  + / -
 *
 * NOTHING is sent in init. Each servo starts from its GlobalsTele preset
 * (HOOD_INIT, FEEDLOCK_BLOCK, INTAKEDEPLOY_UP, FLOWERRAMP_UP, TURRET_BACK) and is first sent
 * when you press one of its buttons, so a servo only moves when you touch it.
 * Telemetry shows "(not sent)" until then.
 *
 *   BACK (init or run)  ALL servos to MID (0.5) at once, then nudge from there.
 *
 * Speed: RATE per second of holding (loop-time independent). Copy the numbers into GlobalsTele.
 */
@Config
@TeleOp(name = "Get Values (servos)", group = "Testing")
public class GetValues extends CommandOpMode {

    public static double RATE = 0.05;   // position change per second held
    public static double MID = 0.5;     // BACK sends every servo here

    private final RobotHardware robot = RobotHardware.getInstance();
    private Telemetry tele;
    private final ElapsedTime dtTimer = new ElapsedTime();

    // value we would send + whether it has been sent yet
    private double hood, feedLock, deploy, flower, turret;
    private boolean hoodSent, feedLockSent, deploySent, flowerSent, turretSent;
    private boolean lastBack = false;

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();
        tele = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot.init(hardwareMap);

        hood = HOOD_INIT;
        feedLock = FEEDLOCK_BLOCK;
        deploy = INTAKEDEPLOY_UP;
        flower = FLOWERRAMP_UP;
        turret = TURRET_BACK;

        while (opModeInInit()) {
            checkMidButton();
            tele.addLine("=== GET VALUES ===  nothing is sent until you press a servo's button");
            show("hood", hood, hoodSent);
            show("feedLock", feedLock, feedLockSent);
            show("intakeDeploy", deploy, deploySent);
            show("flowerRamp", flower, flowerSent);
            show("turret (1+2)", turret, turretSent);
            addControls();
            tele.update();
        }
        dtTimer.reset();
    }

    /** BACK (init or run): every servo to MID (0.5) and sent. */
    private void checkMidButton() {
        boolean back = gamepad1.back;
        if (back && !lastBack) {
            hood = feedLock = deploy = flower = turret = MID;
            robot.hood.setPosition(MID);
            robot.feedLock.setPosition(MID);
            robot.intakeDeploy.setPosition(MID);
            robot.flowerRamp.setPosition(MID);
            robot.turret1.setPosition(MID);
            robot.turret2.setPosition(MID);
            hoodSent = feedLockSent = deploySent = flowerSent = turretSent = true;
        }
        lastBack = back;
    }

    @Override
    public void run() {
        super.run();
        checkMidButton();
        Gamepad g = gamepad1;
        double step = RATE * dtTimer.seconds();
        dtTimer.reset();

        // hood
        if (g.dpad_up || g.dpad_down) {
            hood = nudge(hood, g.dpad_up, g.dpad_down, step);
            robot.hood.setPosition(hood);
            hoodSent = true;
        }
        // feedLock
        if (g.dpad_left || g.dpad_right) {
            feedLock = nudge(feedLock, g.dpad_left, g.dpad_right, step);
            robot.feedLock.setPosition(feedLock);
            feedLockSent = true;
        }
        // intakeDeploy
        if (g.a || g.b) {
            deploy = nudge(deploy, g.a, g.b, step);
            robot.intakeDeploy.setPosition(deploy);
            deploySent = true;
        }
        // flowerRamp
        if (g.x || g.y) {
            flower = nudge(flower, g.x, g.y, step);
            robot.flowerRamp.setPosition(flower);
            flowerSent = true;
        }
        // turret (both servos, same position)
        if (g.left_bumper || g.right_bumper) {
            turret = nudge(turret, g.left_bumper, g.right_bumper, step);
            robot.turret1.setPosition(turret);
            robot.turret2.setPosition(turret);
            turretSent = true;
        }

        show("hood", hood, hoodSent);
        show("feedLock", feedLock, feedLockSent);
        show("intakeDeploy", deploy, deploySent);
        show("flowerRamp", flower, flowerSent);
        show("turret (1+2)", turret, turretSent);
        tele.addLine();
        addControls();
        tele.update();
    }

    private static double nudge(double pos, boolean plus, boolean minus, double step) {
        if (plus) pos += step;
        if (minus) pos -= step;
        return Range.clip(pos, 0, 1);
    }

    private void show(String name, double pos, boolean sent) {
        tele.addData(name, "%.4f%s", pos, sent ? "" : "  (not sent)");
    }

    private void addControls() {
        tele.addLine("--- GAMEPAD 1 (hold) ---");
        tele.addLine("DPAD UP/DOWN hood | DPAD LEFT/RIGHT feedLock");
        tele.addLine("A/B intakeDeploy | X/Y flowerRamp | LB/RB turret");
        tele.addLine("BACK = all servos to " + MID + " (init or run)");
        tele.addData("RATE /s", RATE);
    }
}
