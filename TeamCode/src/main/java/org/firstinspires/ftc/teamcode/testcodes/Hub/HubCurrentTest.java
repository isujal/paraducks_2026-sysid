package org.firstinspires.ftc.teamcode.testcodes.Hub;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * HUB CURRENT TEST - all 8 motors (Control Hub + Expansion Hub)
 * Config file: hubtest_full.xml (same as Hub Test - CH + EH: motors m1..m8)
 *
 * Prints only the raw current of every motor, 3 decimals. All motors get the same power.
 *
 * GAMEPAD 1:  Y = +1.0   B = 0 (stop)   A = -1.0
 *
 * Light telemetry: 10 short lines, no Dashboard, sent every TELEMETRY_MS.
 * Each current read is its own hub command (not bulk cached), 8 per loop.
 */
@TeleOp(name = "Hub Current Test - 8 motors", group = "Test")
public class HubCurrentTest extends CommandOpMode {

    private static final int MOTOR_COUNT = 8;
    private static final int TELEMETRY_MS = 50;      // SDK default is 250 ms

    private final DcMotorEx[] motors = new DcMotorEx[MOTOR_COUNT];
    private double power = 0, sentPower = Double.NaN;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();
        telemetry.setMsTransmissionInterval(TELEMETRY_MS);

        for (int i = 0; i < MOTOR_COUNT; i++) {
            motors[i] = hardwareMap.get(DcMotorEx.class, "m" + (i + 1));
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        telemetry.addLine("Hub Current Test: Y +1 | B 0 | A -1");
        telemetry.update();
    }

    @Override
    public void run() {
        super.run();

        if (gamepad1.y) power = 1.0;
        if (gamepad1.b) power = 0.0;
        if (gamepad1.a) power = -1.0;

        if (power != sentPower) {   // send only when it changes
            for (DcMotorEx m : motors) m.setPower(power);
            sentPower = power;
        }

        telemetry.addLine(String.format("pw %+.0f | loop %.1f ms", power, loopTimer.milliseconds()));
        loopTimer.reset();
        for (int i = 0; i < MOTOR_COUNT; i++) {
            telemetry.addLine(String.format("m%d %.3f A", i + 1, motors[i].getCurrent(CurrentUnit.AMPS)));
        }
        telemetry.addLine("Y +1 | B 0 | A -1");
        telemetry.update();
    }
}
