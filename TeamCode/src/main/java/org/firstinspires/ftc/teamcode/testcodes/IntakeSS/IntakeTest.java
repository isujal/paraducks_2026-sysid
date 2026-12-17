package org.firstinspires.ftc.teamcode.testcodes.IntakeSS;

import static org.firstinspires.ftc.teamcode.hardware.RobotHardware.pressed;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/*
 * Intake + feeder motor test with CURRENT. Both motors are independent. All on GAMEPAD 1.
 *
 * X (init or run)  toggle mode: DIRECT <-> INCREMENT (both motors)
 *
 *                 DIRECT          INCREMENT
 * INTAKE  Y       +1.0            +POWER_STEP
 *         A       -1.0            -POWER_STEP
 *         B       stop            stop
 * FEEDER  DPAD UP    +1.0         +POWER_STEP
 *         DPAD DOWN  -1.0         -POWER_STEP
 *         DPAD RIGHT stop         stop
 * BACK    reset current peaks
 *
 * Positive power = pollen IN (set by the motor directions in RobotHardware).
 * Power is sent only when it changes. Motors are driven directly (not through IntakeSS states),
 * so any power can be tried. Dashboard graph: intake_A, feeder_A, intake_pw, feeder_pw.
 */
@Config
@TeleOp(name = "Intake Test", group = "Testing")
public class IntakeTest extends CommandOpMode {

    public static double POWER_STEP = 0.1;

    private final RobotHardware robot = RobotHardware.getInstance();
    private Telemetry tele;

    private boolean incrementMode = false;
    private double intakePower = 0, feederPower = 0;
    private double sentIntake = Double.NaN, sentFeeder = Double.NaN;   // NaN = force first write
    private double intakePeak = 0, feederPeak = 0;

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();
        tele = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot.init(hardwareMap);

        while (opModeInInit()) {
            robot.readGamepads(gamepad1, gamepad2);
            if (pressed(robot.currentGamepad1.x, robot.previousGamepad1.x)) incrementMode = !incrementMode;

            tele.addLine("=== INTAKE TEST ===  X = toggle mode");
            tele.addData("Mode", modeName());
            addControls();
            tele.update();
        }
    }

    @Override
    public void run() {
        robot.clearBulkCache();
        robot.update();
        robot.readGamepads(gamepad1, gamepad2);
        super.run();

        Gamepad cur = robot.currentGamepad1, prev = robot.previousGamepad1;

        if (pressed(cur.x, prev.x)) incrementMode = !incrementMode;
        if (pressed(cur.back, prev.back)) intakePeak = feederPeak = 0;

        intakePower = handle(intakePower, pressed(cur.y, prev.y), pressed(cur.a, prev.a), pressed(cur.b, prev.b));
        feederPower = handle(feederPower, pressed(cur.dpad_up, prev.dpad_up),
                pressed(cur.dpad_down, prev.dpad_down), pressed(cur.dpad_right, prev.dpad_right));

        if (intakePower != sentIntake) { robot.intake.setPower(intakePower); sentIntake = intakePower; }
        if (feederPower != sentFeeder) { robot.feeder.setPower(feederPower); sentFeeder = feederPower; }

        double intakeA = robot.amps(robot.intake);
        double feederA = robot.amps(robot.feeder);
        intakePeak = Math.max(intakePeak, intakeA);
        feederPeak = Math.max(feederPeak, feederA);

        tele.addData("Mode", modeName());
        tele.addLine();
        tele.addLine("=== INTAKE ===");
        tele.addData("intake_pw", intakePower);
        tele.addData("intake_A", intakeA);
        tele.addData("intake peak A", intakePeak);
        tele.addLine("=== FEEDER ===");
        tele.addData("feeder_pw", feederPower);
        tele.addData("feeder_A", feederA);
        tele.addData("feeder peak A", feederPeak);
        tele.addLine();
        tele.addData("Battery V", robot.voltage);
        tele.addData("Loop ms", robot.loopTimeMs);
        addControls();
        tele.update();
    }

    /** New power for one motor from its up / down / stop buttons. */
    private double handle(double power, boolean up, boolean down, boolean stop) {
        if (stop) return 0;
        if (incrementMode) {
            if (up) power += POWER_STEP;
            if (down) power -= POWER_STEP;
        } else {
            if (up) power = 1.0;
            if (down) power = -1.0;
        }
        return Math.round(Range.clip(power, -1, 1) * 100.0) / 100.0;
    }

    private String modeName() {
        return incrementMode ? "INCREMENT (+/-" + POWER_STEP + ")" : "DIRECT (+/-1)";
    }

    private void addControls() {
        tele.addLine("--- GAMEPAD 1 ---");
        tele.addLine("INTAKE: Y + | A - | B stop");
        tele.addLine("FEEDER: DPAD UP + | DPAD DOWN - | DPAD RIGHT stop");
        tele.addLine("X mode | BACK reset peaks");
    }
}
