package org.firstinspires.ftc.teamcode.testcodes.ShooterSS;

import static org.firstinspires.ftc.teamcode.hardware.RobotHardware.pressed;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/*
 * STANDALONE shooter tuner: shooter1 + shooter2 on the hub's INTERNAL velocity PIDF.
 * Uses only RobotHardware (no subsystems, no Globals). Everything below is tunable on FTC Dashboard
 * (Config -> ShooterPIDFSimple). Changes are sent on the next loop, only when a value changed.
 *
 *   motor.setPIDFCoefficients(RUN_USING_ENCODER, new PIDFCoefficients(kP, kI, kD, kF))
 *   motor.setVelocity(TARGET_VEL)            (ticks/s, both motors the same)
 *
 * GAMEPAD 1:
 *   LB    shooter ON / OFF (toggle)
 *   RB    intake + feeder ON / OFF (toggle)
 *   A     APPLY: re-send ALL values now (TARGET_VEL + kP/kI/kD/kF), even if unchanged
 *   BACK  everything OFF
 *
 * Dashboard graph: target, v1, v2, error.
 */
@Config
@TeleOp(name = "Shooter PIDF Simple", group = "Testing")
public class ShooterPIDFSimple extends CommandOpMode {

    public static double TARGET_VEL = 1900;   // ticks/s
    public static double kP = 40;
    public static double kI = 0;
    public static double kD = 0.1;
    public static double kF = 12.5;

    public static double INTAKE_POWER = 0.8;  // + = pollen in
    public static double FEEDER_POWER = 0.8;

    private final RobotHardware robot = RobotHardware.getInstance();
    private Telemetry tele;

    private boolean shooterOn = false, intakeOn = false;

    // last values sent (NaN = send on the first loop)
    private double sentP = Double.NaN, sentI, sentD, sentF;
    private double sentVel = Double.NaN, sentIntake = Double.NaN, sentFeeder = Double.NaN;
    private int applyCount = 0;

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();
        tele = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot.init(hardwareMap);   // shooters are RUN_USING_ENCODER there

        tele.addLine("Shooter PIDF Simple: LB shooter | RB intake+feeder | BACK all off");
        tele.update();
    }

    @Override
    public void run() {
        robot.clearBulkCache();
        robot.update();
        robot.readGamepads(gamepad1, gamepad2);
        super.run();

        Gamepad g = robot.currentGamepad1, p = robot.previousGamepad1;
        if (pressed(g.left_bumper, p.left_bumper)) shooterOn = !shooterOn;
        if (pressed(g.right_bumper, p.right_bumper)) intakeOn = !intakeOn;
        if (pressed(g.back, p.back)) {
            shooterOn = false;
            intakeOn = false;
        }
        if (pressed(g.a, p.a)) {   // APPLY: forget what was sent, so everything below is sent this loop
            sentP = Double.NaN;
            sentVel = Double.NaN;
            applyCount++;
        }

        // ---- PIDF: send when a k value changed ----
        if (kP != sentP || kI != sentI || kD != sentD || kF != sentF) {
            PIDFCoefficients c = new PIDFCoefficients(kP, kI, kD, kF);
            robot.shooter1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, c);
            robot.shooter2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, c);
            sentP = kP; sentI = kI; sentD = kD; sentF = kF;
        }

        // ---- velocity: send when it changed ----
        double vel = shooterOn ? TARGET_VEL : 0;
        if (vel != sentVel) {
            robot.shooter1.setVelocity(vel);
            robot.shooter2.setVelocity(vel);
            sentVel = vel;
        }

        // ---- intake + feeder ----
        double ip = intakeOn ? INTAKE_POWER : 0, fp = intakeOn ? FEEDER_POWER : 0;
        if (ip != sentIntake) { robot.intake.setPower(ip); sentIntake = ip; }
        if (fp != sentFeeder) { robot.feeder.setPower(fp); sentFeeder = fp; }

        // ---- telemetry ----
        double v1 = robot.shooter1.getVelocity(), v2 = robot.shooter2.getVelocity();
        tele.addData("shooter", shooterOn ? "ON" : "OFF");
        tele.addData("target", vel);
        tele.addData("v1", v1);
        tele.addData("Shooter1 Current",robot.shooter1.getCurrent(CurrentUnit.AMPS));

        tele.addLine();
        tele.addData("v2", v2);
        tele.addData("Shooter2 Current",robot.shooter2.getCurrent(CurrentUnit.AMPS));
        tele.addLine();

        tele.addData("error", vel - (v1 + v2) / 2);
        tele.addData("PIDF sent", "%.3f / %.3f / %.3f / %.3f", sentP, sentI, sentD, sentF);
        tele.addData("Dashboard now", "vel %.0f | %.3f / %.3f / %.3f / %.3f", TARGET_VEL, kP, kI, kD, kF);
        tele.addData("A = apply all (presses)", applyCount);
        tele.addData("intake+feeder", intakeOn ? "ON" : "OFF");
        tele.addData("battery V", robot.voltage);
        tele.addData("loop ms", robot.loopTimeMs);
        tele.addLine("LB shooter | RB intake+feeder | A apply all | BACK all off");
        tele.update();
    }

    @Override
    public void reset() {
        robot.stopAll();
        super.reset();
    }
}
