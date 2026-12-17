package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

public class PrintData {
    private static final String[] sections = {
            "Critical Info",
            "Follower",
            "Intake",
            "Shooter",
            "Turret",
            "Hood",
            "Beambreakers"
    };

    private static final boolean[] enabled = new boolean[sections.length];
    private static int cursor = 0;

    public static void menu(Gamepad gamepad, Gamepad previousGamepad, Telemetry telemetry) {
        if (gamepad.dpad_down && !previousGamepad.dpad_down) {
            cursor = (cursor + 1) % sections.length;
        }

        if (gamepad.dpad_up && !previousGamepad.dpad_up) {
            cursor = (cursor - 1 + sections.length) % sections.length;
        }

        if (gamepad.dpad_right && !previousGamepad.dpad_right) {
            enabled[cursor] = !enabled[cursor];
        }

        telemetry.addLine("Dpad Up/Down: Select | Right: Toggle");

        for (int i = 0; i < sections.length; i++) {
            telemetry.addLine((i == cursor ? "> " : "  ") + (enabled[i] ? "[ON] " : "[OFF] ") + sections[i]);
        }
    }

    public static void print(RobotHardware robot, Follower follower, Telemetry telemetry) {
        if (enabled[0]) {
            telemetry.addLine("");
            telemetry.addLine("***Critical Info***");
            telemetry.addData("Alliance", RobotHardware.getAlliance());
            telemetry.addData("Battery (V)", robot.voltage);
            telemetry.addData("Loop (ms)", robot.loopTimeMs);
        }

        if (enabled[1]) {
            telemetry.addLine("");
            telemetry.addLine("***Robot Pose***");
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));
        }

        if (enabled[2]) {
            telemetry.addLine("");
            telemetry.addLine("***Intake***");
            telemetry.addData("Intake power", robot.intake.getPower());
            telemetry.addData("Intake current", robot.amps(robot.intake));
            telemetry.addData("Feeder power", robot.feeder.getPower());
            telemetry.addData("Feeder current", robot.amps(robot.feeder));
            telemetry.addData("Intake deploy pos", robot.intakeDeploy.getPosition());
            telemetry.addData("Flower ramp pos", robot.flowerRamp.getPosition());
            telemetry.addData("Feed lock pos", robot.feedLock.getPosition());
        }

        if (enabled[3]) {
            telemetry.addLine("");
            telemetry.addLine("***Shooter***");
            telemetry.addData("Shooter1 velocity", robot.shooter1.getVelocity());
            telemetry.addData("Shooter1 current", robot.amps(robot.shooter1));
            telemetry.addData("Shooter2 velocity", robot.shooter2.getVelocity());
            telemetry.addData("Shooter2 current", robot.amps(robot.shooter2));
        }

        if (enabled[4]) {
            telemetry.addLine("");
            telemetry.addLine("***Turret***");
            telemetry.addData("Turret1 position", robot.turret1.getPosition());
            telemetry.addData("Turret2 position", robot.turret2.getPosition());
        }

        if (enabled[5]) {
            telemetry.addLine("");
            telemetry.addLine("***Hood***");
            telemetry.addData("Hood position", robot.hood.getPosition());
        }

        if (enabled[6]) {
            telemetry.addLine("");
            telemetry.addLine("***Beambreakers*** (true = blocked)");
            telemetry.addData("b1 intake", RobotHardware.blocked(robot.b1_intake));
            telemetry.addData("b2 intake", RobotHardware.blocked(robot.b2_intake));
            telemetry.addData("b3 feeder", RobotHardware.blocked(robot.b3_feeder));
            telemetry.addData("b4 feeder", RobotHardware.blocked(robot.b4_feeder));
            telemetry.addData("b5 feedlock", RobotHardware.blocked(robot.b5_feedlock));
            telemetry.addData("Empty", robot.isEmpty());
        }
    }
}