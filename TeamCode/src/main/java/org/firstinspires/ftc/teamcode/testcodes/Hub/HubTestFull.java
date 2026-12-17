package org.firstinspires.ftc.teamcode.testcodes.Hub;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.List;

/**
 * HUB TEST - Control Hub + Expansion Hub
 * Config file: hubtest_full.xml
 *
 * Tests every peripheral port. ALL controls are on GAMEPAD 1.
 *
 * INIT  : DPAD LEFT  = Motor Mode 1 (Direct)
 *         DPAD RIGHT = Motor Mode 2 (Increment)
 *
 * RUN   : MOTORS  Mode 1 -> Y = +1.0 | A = -1.0 | B = 0 (stop)
 *                 Mode 2 -> Y = +STEP | A = -STEP | B = 0 (stop)
 *         SERVOS  LB = 0.0 | X = 0.5 | RB = 1.0 | DPAD UP/DOWN = +/- STEP
 *         BACK    reset IMU yaw + motor encoders
 *
 * Tunable live from FTC Dashboard (@Config):
 *   motorStep, servoStep, servoLow, servoMid, servoHigh
 */
@Config
@TeleOp(name = "Hub Test - CH + EH", group = "Test")
public class HubTestFull extends CommandOpMode {

    // ---------------- Port counts ----------------
    private static final String TITLE         = "HUB TEST (CONTROL + EXPANSION)";
    private static final int    MOTOR_COUNT   = 8;
    private static final int    SERVO_COUNT   = 12;
    private static final int    COLOR_COUNT   = 7;
    private static final int    DIGITAL_COUNT = 16;
    private static final int    ANALOG_COUNT  = 8;

    // ---------------- Tuning (live-editable in Dashboard) ----------------
    // Must be public static and NOT final, or Dashboard can't see or edit them.
    public static double motorStep = 0.10;   // Mode 2 increment
    public static double servoStep = 0.05;   // DPAD UP/DOWN increment
    public static double servoLow  = 0.0;    // LB preset
    public static double servoMid  = 0.5;    // X preset
    public static double servoHigh = 1.0;    // RB preset

    // ---------------- Hardware ----------------
    private final DcMotorEx[]       motors   = new DcMotorEx[MOTOR_COUNT];
    private final Servo[]           servos   = new Servo[SERVO_COUNT];
    private final RevColorSensorV3[] colors  = new RevColorSensorV3[COLOR_COUNT];
    private final DigitalChannel[]  digitals = new DigitalChannel[DIGITAL_COUNT];
    private final AnalogInput[]     analogs  = new AnalogInput[ANALOG_COUNT];
    private IMU imu;
    private boolean imuReady = false;
    private List<LynxModule> hubs;

    // ---------------- Gamepad snapshots (edge detection) ----------------
    private final Gamepad currentGamepad1  = new Gamepad();
    private final Gamepad previousGamepad1 = new Gamepad();

    // ---------------- State ----------------
    private boolean incrementMode = false;        // false = Mode 1 (Direct), true = Mode 2 (Increment)
    private double  motorPower    = 0.0;          // power we WANT
    private double  appliedPower  = Double.NaN;   // power last SENT (NaN forces first write)
    private double  servoPos      = servoMid;
    private final ElapsedTime loopTimer = new ElapsedTime();

    // =====================================================================
    // INIT
    // =====================================================================
    @Override
    public void initialize() {
        telemetry.setMsTransmissionInterval(100);

        // Bulk caching: one read per hub per loop instead of one per sensor call
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        for (int i = 0; i < MOTOR_COUNT; i++) {
            motors[i] = hardwareMap.get(DcMotorEx.class, "m" + (i + 1));
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // spin by hand to check encoders
        }
        resetEncoders();

        for (int i = 0; i < SERVO_COUNT; i++) {
            servos[i] = hardwareMap.get(Servo.class, "s" + (i + 1));
        }
        for (int i = 0; i < COLOR_COUNT; i++) {
            colors[i] = hardwareMap.get(RevColorSensorV3.class, "cs" + (i + 1));
        }
        for (int i = 0; i < DIGITAL_COUNT; i++) {
            digitals[i] = hardwareMap.get(DigitalChannel.class, "d" + (i + 1));
            digitals[i].setMode(DigitalChannel.Mode.INPUT);
        }
        for (int i = 0; i < ANALOG_COUNT; i++) {
            analogs[i] = hardwareMap.get(AnalogInput.class, "a" + (i + 1));
        }

        imu = hardwareMap.get(IMU.class, "imu");
        imuReady = imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.LEFT)));
        imu.resetYaw();

        // ---------- Init loop: choose motor mode ----------
        while (opModeInInit()) {
            updateGamepads();

            if (pressed(currentGamepad1.dpad_left,  previousGamepad1.dpad_left))  incrementMode = false;
            if (pressed(currentGamepad1.dpad_right, previousGamepad1.dpad_right)) incrementMode = true;

            telemetry.addLine("=== " + TITLE + " ===");
            telemetry.addLine("Select MOTOR MODE, then press START");
            telemetry.addLine("  DPAD LEFT  : Mode 1 - Direct (0 / +1 / -1)");
            telemetry.addLine("  DPAD RIGHT : Mode 2 - Increment (+/-" + motorStep + ")");
            telemetry.addData(">> Selected", modeName());
            telemetry.addData("IMU", imuReady ? "OK (" + imu.getDeviceName() + ")" : "INIT FAILED - check IMU type in config");
            telemetry.addLine();
            addControlsLegend();
            telemetry.update();
        }

        // Servos only move once START is pressed
        setServos(servoPos);
        loopTimer.reset();
    }

    // =====================================================================
    // RUN (called every loop after START)
    // =====================================================================
    @Override
    public void run() {
        super.run(); // keeps the FTCLib CommandScheduler running

        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
        updateGamepads();

        handleMotorInputs();
        handleServoInputs();
        handleUtilityInputs();
        applyMotorPower();

        // ---------- 1. MOTORS ----------
        telemetry.addLine("=== 1. MOTORS ===");
        telemetry.addData("Mode", modeName());
        telemetry.addData("Cmd Power", "%+.2f", motorPower);
        for (int i = 0; i < MOTOR_COUNT; i++) {
            telemetry.addData("m" + (i + 1), "%+.2f pw | %.2f A | %.0f t/s | %d enc",
                    motorPower,
                    motors[i].getCurrent(CurrentUnit.AMPS),
                    motors[i].getVelocity(),
                    motors[i].getCurrentPosition());
        }

        // ---------- 2. SERVOS ----------
        telemetry.addLine();
        telemetry.addLine("=== 2. SERVOS (commanded pos) ===");
        StringBuilder line = new StringBuilder();
        for (int i = 0; i < SERVO_COUNT; i++) {
            line.append(String.format("s%d: %.2f   ", i + 1, servos[i].getPosition()));
            if ((i + 1) % 3 == 0 || i == SERVO_COUNT - 1) {
                telemetry.addLine(line.toString());
                line.setLength(0);
            }
        }

        // ---------- 3. IMU ----------
        YawPitchRollAngles ypr = imu.getRobotYawPitchRollAngles();
        telemetry.addLine();
        telemetry.addLine("=== 3. IMU ===");
        telemetry.addData("Status", imuReady ? "OK (" + imu.getDeviceName() + ")" : "INIT FAILED - check IMU type in config");
        telemetry.addData("Yaw / Pitch / Roll", "%.1f / %.1f / %.1f deg",
                ypr.getYaw(AngleUnit.DEGREES),
                ypr.getPitch(AngleUnit.DEGREES),
                ypr.getRoll(AngleUnit.DEGREES));

        // ---------- 4. I2C COLOR SENSORS ----------
        telemetry.addLine();
        telemetry.addLine("=== 4. I2C COLOR SENSORS ===");
        for (int i = 0; i < COLOR_COUNT; i++) {
            telemetry.addData("cs" + (i + 1), "R %d  G %d  B %d | %.1f cm",
                    colors[i].red(), colors[i].green(), colors[i].blue(),
                    colors[i].getDistance(DistanceUnit.CM));
        }

        // ---------- 5. DIGITAL ----------
        telemetry.addLine();
        telemetry.addLine("=== 5. DIGITAL ===");
        for (int i = 0; i < DIGITAL_COUNT; i++) {
            line.append(String.format("d%d: %s   ", i + 1, digitals[i].getState() ? "HI" : "LO"));
            if ((i + 1) % 4 == 0 || i == DIGITAL_COUNT - 1) {
                telemetry.addLine(line.toString());
                line.setLength(0);
            }
        }

        // ---------- 6. ANALOG ----------
        telemetry.addLine();
        telemetry.addLine("=== 6. ANALOG ===");
        for (int i = 0; i < ANALOG_COUNT; i++) {
            line.append(String.format("a%d: %.2f V   ", i + 1, analogs[i].getVoltage()));
            if ((i + 1) % 2 == 0 || i == ANALOG_COUNT - 1) {
                telemetry.addLine(line.toString());
                line.setLength(0);
            }
        }

        // ---------- Controls + loop time ----------
        telemetry.addLine();
        addControlsLegend();
        telemetry.addData("Loop", "%.1f ms", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.update();
    }

    // =====================================================================
    // INPUT HANDLERS (all gamepad1, all edge-triggered)
    // =====================================================================
    private void handleMotorInputs() {
        if (pressed(currentGamepad1.b, previousGamepad1.b)) {
            motorPower = 0.0;
        }

        if (incrementMode) {
            // Mode 2: step power up / down
            if (pressed(currentGamepad1.y, previousGamepad1.y)) motorPower += motorStep;
            if (pressed(currentGamepad1.a, previousGamepad1.a)) motorPower -= motorStep;
        } else {
            // Mode 1: jump straight to full power
            if (pressed(currentGamepad1.y, previousGamepad1.y)) motorPower = 1.0;
            if (pressed(currentGamepad1.a, previousGamepad1.a)) motorPower = -1.0;
        }

        motorPower = round2(Range.clip(motorPower, -1.0, 1.0));
    }

    private void handleServoInputs() {
        double target = servoPos;

        if (pressed(currentGamepad1.left_bumper,  previousGamepad1.left_bumper))  target = servoLow;
        if (pressed(currentGamepad1.x,            previousGamepad1.x))            target = servoMid;
        if (pressed(currentGamepad1.right_bumper, previousGamepad1.right_bumper)) target = servoHigh;
        if (pressed(currentGamepad1.dpad_up,      previousGamepad1.dpad_up))      target += servoStep;
        if (pressed(currentGamepad1.dpad_down,    previousGamepad1.dpad_down))    target -= servoStep;

        target = round2(Range.clip(target, 0.0, 1.0));
        if (target != servoPos) {      // only write when it changes
            servoPos = target;
            setServos(servoPos);
        }
    }

    private void handleUtilityInputs() {
        if (pressed(currentGamepad1.back, previousGamepad1.back)) {
            imu.resetYaw();
            resetEncoders();
        }
    }

    // =====================================================================
    // HELPERS
    // =====================================================================
    private void updateGamepads() {
        previousGamepad1.copy(currentGamepad1);
        currentGamepad1.copy(gamepad1);
    }

    /** True only on the loop the button goes from released to pressed. */
    private boolean pressed(boolean current, boolean previous) {
        return current && !previous;
    }

    /** One owner for motor power: only sends a command when the value changes. */
    private void applyMotorPower() {
        if (motorPower == appliedPower) return;
        for (DcMotorEx m : motors) {
            m.setPower(motorPower);
        }
        appliedPower = motorPower;
    }

    private void setServos(double pos) {
        for (Servo s : servos) {
            s.setPosition(pos);
        }
    }

    private void resetEncoders() {
        for (DcMotorEx m : motors) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        appliedPower = Double.NaN; // re-send power after the reset
    }

    private String modeName() {
        return incrementMode ? "Mode 2 - Increment" : "Mode 1 - Direct";
    }

    private double round2(double v) {
        return Math.round(v * 100.0) / 100.0;
    }

    private void addControlsLegend() {
        telemetry.addLine("--- CONTROLS (GAMEPAD 1) ---");
        if (incrementMode) {
            telemetry.addLine("MOTOR : Y = +" + motorStep + " | A = -" + motorStep + " | B = STOP");
        } else {
            telemetry.addLine("MOTOR : Y = +1.0 | A = -1.0 | B = STOP");
        }
        telemetry.addLine("SERVO : LB = " + servoLow + " | X = " + servoMid + " | RB = " + servoHigh);
        telemetry.addLine("SERVO : DPAD UP = +" + servoStep + " | DPAD DOWN = -" + servoStep);
        telemetry.addLine("BACK  : Reset IMU yaw + encoders");
    }
}