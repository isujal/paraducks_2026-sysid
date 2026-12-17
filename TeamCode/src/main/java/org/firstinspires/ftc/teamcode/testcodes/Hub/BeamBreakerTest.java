package org.firstinspires.ftc.teamcode.testcodes.Hub;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.ALL_BROKEN_S;
import static org.firstinspires.ftc.teamcode.hardware.RobotHardware.blocked;
import static org.firstinspires.ftc.teamcode.hardware.RobotHardware.pressed;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/*
 * Beam breaker test: b1_intake, b2_intake, b3_feeder, b4_feeder, b5_feedlock (config "b1".."b5").
 * Moves nothing. Works in INIT too, so you can check wiring without pressing START.
 *
 * Per beam: BLOCKED / clear (RobotHardware.blocked = raw LOW), raw state, how many times it
 * was broken, and how long the last break lasted (catches a beam that flickers).
 * Also: robot.isEmpty() and the FULL check used by IntakeUntilFullCommand
 * (all 5 blocked for ALL_BROKEN_S).
 *
 * GAMEPAD 1: A = reset counts.
 * Dashboard graph: b1..b5 (1 = blocked).
 */
@TeleOp(name = "Beam Breaker Test", group = "Test")
public class BeamBreakerTest extends CommandOpMode {

    private static final String[] NAMES = {"b1 intake", "b2 intake", "b3 feeder", "b4 feeder", "b5 feedlock"};

    private final RobotHardware robot = RobotHardware.getInstance();
    private Telemetry tele;
    private DigitalChannel[] beams;

    private final boolean[] wasBlocked = new boolean[5];
    private final int[] breaks = new int[5];
    private final double[] lastBreakS = new double[5];
    private final ElapsedTime[] breakTimer = new ElapsedTime[5];
    private final ElapsedTime allBlockedTimer = new ElapsedTime();
    private boolean allWereBlocked = false;

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();
        tele = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot.init(hardwareMap);
        beams = new DigitalChannel[]{robot.b1_intake, robot.b2_intake, robot.b3_feeder, robot.b4_feeder, robot.b5_feedlock};
        for (int i = 0; i < 5; i++) {
            beams[i].setMode(DigitalChannel.Mode.INPUT);
            breakTimer[i] = new ElapsedTime();
        }

        while (opModeInInit()) {
            loopBody();
        }
    }

    @Override
    public void run() {
        super.run();
        loopBody();
    }

    private void loopBody() {
        robot.clearBulkCache();
        robot.readGamepads(gamepad1, gamepad2);
        if (pressed(robot.currentGamepad1.a, robot.previousGamepad1.a)) {
            for (int i = 0; i < 5; i++) { breaks[i] = 0; lastBreakS[i] = 0; }
        }

        boolean all = true;
        for (int i = 0; i < 5; i++) {
            boolean raw = beams[i].getState();
            boolean b = blocked(beams[i]);
            all &= b;

            if (b && !wasBlocked[i]) {            // just broke
                breaks[i]++;
                breakTimer[i].reset();
            } else if (!b && wasBlocked[i]) {     // just cleared
                lastBreakS[i] = breakTimer[i].seconds();
            }
            wasBlocked[i] = b;

            tele.addData(NAMES[i], "%s  (raw %s)  breaks %d  last %.3f s",
                    b ? "BLOCKED" : "clear", raw ? "HI" : "LO", breaks[i], lastBreakS[i]);
            tele.addData("b" + (i + 1), b ? 1 : 0);
        }

        if (all && !allWereBlocked) allBlockedTimer.reset();
        allWereBlocked = all;
        boolean full = all && allBlockedTimer.seconds() >= ALL_BROKEN_S;

        tele.addLine();
        tele.addData("isEmpty()", robot.isEmpty());
        tele.addData("All 5 blocked", all ? String.format("yes, %.2f s", allBlockedTimer.seconds()) : "no");
        tele.addData("FULL (>= ALL_BROKEN_S " + ALL_BROKEN_S + " s)", full);
        tele.addLine("A = reset counts");
        tele.update();
    }
}
