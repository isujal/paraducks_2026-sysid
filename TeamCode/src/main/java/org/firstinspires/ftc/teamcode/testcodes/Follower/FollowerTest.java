package org.firstinspires.ftc.teamcode.testcodes.Follower;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/*
 * Drive test (robot / field centric) + drive motor CURRENT.
 *
 * INIT: A toggles field centric.
 * RUN : left stick drive, right stick X turn.
 *
 * Current: live and peak amps per drive motor + total. A (in RUN) resets the peaks.
 * Each current read is a separate hub command (~1-2 ms each, 4 per loop).
 */
@TeleOp(name = "Follower Test", group = "Testing")
public class FollowerTest extends CommandOpMode {
    private static final String[] NAMES = {"fl", "fr", "bl", "br"};   // same names as Constants

    private Follower follower;
    private Telemetry tele;
    private final DcMotorEx[] motors = new DcMotorEx[4];
    private final double[] peak = new double[4];

    private boolean fieldCentric;
    private boolean lastA = false;

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();
        tele = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        follower = Constants.create(hardwareMap);
        for (int i = 0; i < 4; i++) motors[i] = hardwareMap.get(DcMotorEx.class, NAMES[i]);

        while (opModeInInit()) {
            if (gamepad1.a && !lastA) {
                fieldCentric = !fieldCentric;
            }
            lastA = gamepad1.a;

            tele.addLine("A: toggle field centric");
            tele.addData("Field centric", fieldCentric);
            tele.update();
        }
    }

    @Override
    public void run() {
        super.run();

        if (!fieldCentric) {
            follower.manual(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        }
        else {
            DrivePowers powers = ManualDrive.fieldCentric(
                    gamepad1.left_stick_y,
                    gamepad1.left_stick_x,
                    gamepad1.right_stick_x,
                    follower.pose().heading()
            );
            follower.manual(powers);
        }
        follower.update();

        // A: reset peaks
        if (gamepad1.a && !lastA) java.util.Arrays.fill(peak, 0);
        lastA = gamepad1.a;

        tele.addData("Field centric", fieldCentric);
        tele.addData("x", follower.pose().x());
        tele.addData("y", follower.pose().y());
        tele.addData("heading", Math.toDegrees(follower.pose().heading()));

        tele.addLine();
        tele.addLine("=== DRIVE CURRENT (A) live | peak ===  A = reset peaks");
        double total = 0;
        for (int i = 0; i < 4; i++) {
            double a = motors[i].getCurrent(CurrentUnit.AMPS);
            peak[i] = Math.max(peak[i], a);
            total += a;
            tele.addData(NAMES[i], "%.2f | %.2f", a, peak[i]);
        }
        tele.addData("total", "%.2f", total);
        tele.update();
    }
}
