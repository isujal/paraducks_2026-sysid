package org.firstinspires.ftc.teamcode.sysid;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.IOException;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/*
 * SYSID: DRIVE - records what the laptop needs to fit kS, kV, kA for each drive axis
 * (forward, strafe, turn), measured by the Pinpoint. The drive motors have no encoders.
 *
 * Each hold writes one file in /sdcard/FIRST/sysid/ in the same format as "SysId: Characterise",
 * so the same fitter reads it:
 *     python sim/sysid/fit_sysid.py --fit-delay logs/<date>/drive_forward_*.csv
 *   mechanism drive_forward / drive_strafe : position, velocity in inches along the axis
 *   mechanism drive_turn                   : position, velocity in degrees (CCW +)
 *
 * INIT:  put the robot where it has room (see the test sheet), then START.
 * RUN:   dpad LEFT / RIGHT picks the axis (FORWARD -> STRAFE -> TURN).
 *        HOLD a button to run a test. RELEASE = motors stop (dead-man). One hold = one file.
 *          A  quasistatic +   (voltage ramps RAMP_VOLTS_PER_SEC)   + = forward / left / CCW
 *          B  quasistatic -
 *          X  dynamic +       (sudden STEP_VOLTS)
 *          Y  dynamic -
 *        A test also stops by itself at its distance / angle / voltage limit.
 *        Run "+" then "-" so the robot comes back to where it started.
 *
 * Voltage is battery-compensated: every wheel gets the same volts, signs from the mecanum mix
 * (fl = f - s - t, fr = f + s + t, bl = f + s - t, br = f - s + t, Pedro: strafe left +, turn CCW +).
 * Tunables live in Dashboard under "DriveSysIdOpMode".
 */
@Config
@TeleOp(name = "SysId: Drive", group = "SysId")
public class DriveSysIdOpMode extends LinearOpMode {

    public static double RAMP_VOLTS_PER_SEC = 1.0;
    public static double STEP_VOLTS = 6.0;
    public static double MAX_VOLTS = 9.0;            // quasistatic ends here
    public static double QUASI_MAX_INCHES = 72;      // forward / strafe: stop after this distance
    public static double DYN_MAX_INCHES = 60;
    public static double TURN_QUASI_MAX_DEG = 1440;  // 4 turns
    public static double TURN_DYN_MAX_DEG = 1080;    // 3 turns
    public static double MIN_BATTERY = 11.5;         // refuse to start a test below this (resting)
    public static boolean LOG_CURRENT = false;       // 4 current reads ~ +10 ms per loop

    private enum Axis {
        FORWARD("drive_forward", "in", 1, 1, 1, 1),
        STRAFE("drive_strafe", "in", -1, 1, 1, -1),
        TURN("drive_turn", "deg", -1, 1, -1, 1);

        final String mechanism;
        final String unit;
        final double[] mix;   // fl, fr, bl, br

        Axis(String mechanism, String unit, double fl, double fr, double bl, double br) {
            this.mechanism = mechanism;
            this.unit = unit;
            this.mix = new double[]{fl, fr, bl, br};
        }
    }

    private enum Test {
        QUASISTATIC_FORWARD("quasistatic-forward", 1, true),
        QUASISTATIC_REVERSE("quasistatic-reverse", -1, true),
        DYNAMIC_FORWARD("dynamic-forward", 1, false),
        DYNAMIC_REVERSE("dynamic-reverse", -1, false);

        final String label;
        final int sign;
        final boolean ramp;

        Test(String label, int sign, boolean ramp) {
            this.label = label;
            this.sign = sign;
            this.ramp = ramp;
        }
    }

    private static final String[] MOTOR_NAMES = {"fl", "fr", "bl", "br"};

    private List<LynxModule> hubs;
    private VoltageSensor battery;
    private DcMotorEx[] motors;
    private PinpointLocalizer pinpoint;
    private Axis axis = Axis.FORWARD;
    private int filesSaved = 0;
    private String lastMessage = "No runs yet";

    // pose bookkeeping
    private double headingUnwrapped;
    private double lastHeading;
    private boolean haveHeading = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        battery = hardwareMap.voltageSensor.iterator().next();
        setUpMotors();
        pinpoint = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        pinpoint.setPose(new Pose(0, 0, 0));

        while (!isStarted() && !isStopRequested()) {
            readPose();
            telemetry.addLine("SysId: Drive. Room needed: 8 ft straight ahead / to the left, or a clear 3 ft circle for TURN.");
            telemetry.addData("Battery", "%.2f V (want > 12.8 V resting)", battery.getVoltage());
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) return;

        boolean lastLeft = false;
        boolean lastRight = false;
        try {
            while (opModeIsActive()) {
                if (gamepad1.dpad_right && !lastRight) axis = Axis.values()[(axis.ordinal() + 1) % Axis.values().length];
                if (gamepad1.dpad_left && !lastLeft) axis = Axis.values()[(axis.ordinal() + Axis.values().length - 1) % Axis.values().length];
                lastLeft = gamepad1.dpad_left;
                lastRight = gamepad1.dpad_right;

                Test test = heldTest();
                if (test != null) {
                    double v = battery.getVoltage();
                    if (v < MIN_BATTERY) {
                        lastMessage = String.format(Locale.US, "Battery %.2f V < %.1f V: charge it first", v, MIN_BATTERY);
                        waitForRelease(test);
                    } else {
                        runTest(test);
                    }
                } else {
                    showIdle();
                }
            }
        } finally {
            setVolts(0, 12);
        }
    }

    // ------------------------------------------------------------------ setup

    private void setUpMotors() {
        DcMotorSimple.Direction[] dirs = {
                DcMotorSimple.Direction.FORWARD, DcMotorSimple.Direction.REVERSE,
                DcMotorSimple.Direction.FORWARD, DcMotorSimple.Direction.REVERSE};   // = pedro/Constants
        motors = new DcMotorEx[MOTOR_NAMES.length];
        for (int i = 0; i < motors.length; i++) {
            DcMotorEx m = hardwareMap.get(DcMotorEx.class, MOTOR_NAMES[i]);
            m.setDirection(dirs[i]);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setPower(0);
            motors[i] = m;
        }
    }

    // ------------------------------------------------------------------ tests

    private Test heldTest() {
        if (gamepad1.a) return Test.QUASISTATIC_FORWARD;
        if (gamepad1.b) return Test.QUASISTATIC_REVERSE;
        if (gamepad1.x) return Test.DYNAMIC_FORWARD;
        if (gamepad1.y) return Test.DYNAMIC_REVERSE;
        return null;
    }

    private boolean stillHeld(Test test) {
        switch (test) {
            case QUASISTATIC_FORWARD: return gamepad1.a;
            case QUASISTATIC_REVERSE: return gamepad1.b;
            case DYNAMIC_FORWARD: return gamepad1.x;
            case DYNAMIC_REVERSE: return gamepad1.y;
            default: return false;
        }
    }

    private void runTest(Test test) {
        String[] columns = {"t", "dt", "volts_cmd", "volts_applied", "battery", "power", "position", "velocity",
                "x", "y", "heading_deg", "vx_field", "vy_field", "omega_deg",
                "amps_fl", "amps_fr", "amps_bl", "amps_br"};
        Map<String, String> meta = new LinkedHashMap<>();
        meta.put("mechanism", axis.mechanism);
        meta.put("type", "SIMPLE");
        meta.put("test", test.label);
        meta.put("unit", axis.unit);
        meta.put("ticks_per_unit", "1");
        meta.put("arm_zero_deg", "0");
        meta.put("ramp_volts_per_sec", Double.toString(RAMP_VOLTS_PER_SEC));
        meta.put("step_volts", Double.toString(STEP_VOLTS));
        meta.put("motors", "fl+fr+bl+br");
        meta.put("mix_fl_fr_bl_br", axis.mix[0] + " " + axis.mix[1] + " " + axis.mix[2] + " " + axis.mix[3]);
        meta.put("sensor", "pinpoint");

        SysIdLogger log;
        try {
            log = new SysIdLogger(axis.mechanism, test.label, meta, columns);
        } catch (IOException e) {
            lastMessage = "Could not open log file: " + e.getMessage();
            waitForRelease(test);
            return;
        }

        // Reference: where the robot is and which way it faces when the test starts.
        for (LynxModule hub : hubs) hub.clearBulkCache();
        PoseSample p0 = readPose();
        double cos0 = Math.cos(Math.toRadians(p0.headingDeg));
        double sin0 = Math.sin(Math.toRadians(p0.headingDeg));

        ElapsedTime clock = new ElapsedTime();
        double lastT = 0;
        double[] row = new double[columns.length];
        String endReason = "button released";

        try {
            while (opModeIsActive() && stillHeld(test)) {
                for (LynxModule hub : hubs) hub.clearBulkCache();
                double batt = battery.getVoltage();
                PoseSample p = readPose();
                double t = clock.seconds();

                // position / velocity along the tested axis
                double dx = p.x - p0.x, dy = p.y - p0.y;
                double position, velocity;
                double h = Math.toRadians(p.headingDeg);
                switch (axis) {
                    case FORWARD:
                        position = dx * cos0 + dy * sin0;
                        velocity = p.vx * Math.cos(h) + p.vy * Math.sin(h);
                        break;
                    case STRAFE:
                        position = -dx * sin0 + dy * cos0;
                        velocity = -p.vx * Math.sin(h) + p.vy * Math.cos(h);
                        break;
                    default:
                        position = p.headingDeg - p0.headingDeg;
                        velocity = p.omegaDeg;
                        break;
                }

                double volts = test.ramp ? test.sign * RAMP_VOLTS_PER_SEC * t : test.sign * STEP_VOLTS;
                volts = Range.clip(volts, -MAX_VOLTS, MAX_VOLTS);
                double limit = axis == Axis.TURN
                        ? (test.ramp ? TURN_QUASI_MAX_DEG : TURN_DYN_MAX_DEG)
                        : (test.ramp ? QUASI_MAX_INCHES : DYN_MAX_INCHES);
                if (Math.abs(position) >= limit) endReason = "distance limit";
                else if (test.ramp && Math.abs(volts) >= MAX_VOLTS) endReason = "voltage limit";
                else if (Double.isNaN(position) || Double.isNaN(velocity)) endReason = "pinpoint reading NaN";
                boolean stop = !endReason.equals("button released");
                if (stop) volts = 0;
                double power = setVolts(volts, batt);

                int k = 0;
                row[k++] = t;
                row[k++] = t - lastT;
                row[k++] = volts;
                row[k++] = power * batt;
                row[k++] = batt;
                row[k++] = power;
                row[k++] = position;
                row[k++] = velocity;
                row[k++] = p.x;
                row[k++] = p.y;
                row[k++] = p.headingDeg;
                row[k++] = p.vx;
                row[k++] = p.vy;
                row[k++] = p.omegaDeg;
                for (DcMotorEx m : motors) row[k++] = LOG_CURRENT ? m.getCurrent(CurrentUnit.AMPS) : Double.NaN;
                log.row(row);
                lastT = t;
                showRunning(test, t, volts, batt, position, velocity);
                if (stop) break;
            }
        } catch (IOException e) {
            endReason = "write error: " + e.getMessage();
        } finally {
            setVolts(0, 12);
            try {
                log.close();
                filesSaved++;
                lastMessage = String.format(Locale.US, "Saved %s (%s, %.1f s)", log.file.getName(), endReason, lastT);
            } catch (IOException e) {
                lastMessage = "Could not close log file: " + e.getMessage();
            }
        }
        waitForRelease(test);
    }

    private void waitForRelease(Test test) {
        while (opModeIsActive() && stillHeld(test)) {
            showIdle();
        }
    }

    // ------------------------------------------------------------------ hardware

    private static class PoseSample {
        double x, y, headingDeg, vx, vy, omegaDeg;
    }

    /** Pinpoint pose + field-frame velocity. Heading is unwrapped (keeps counting past 360). */
    private PoseSample readPose() {
        pinpoint.update();
        Pose pose = pinpoint.pose();
        Velocity vel = pinpoint.velocity();
        double h = pose.heading();
        if (!haveHeading) {
            headingUnwrapped = h;
            haveHeading = true;
        } else {
            double d = h - lastHeading;
            while (d > Math.PI) d -= 2 * Math.PI;
            while (d < -Math.PI) d += 2 * Math.PI;
            headingUnwrapped += d;
        }
        lastHeading = h;
        PoseSample s = new PoseSample();
        s.x = pose.x();
        s.y = pose.y();
        s.headingDeg = Math.toDegrees(headingUnwrapped);
        s.vx = vel.vx;
        s.vy = vel.vy;
        s.omegaDeg = Math.toDegrees(vel.omega);
        return s;
    }

    /** Same volts on every wheel (battery-compensated), signs from the axis mix. Returns the power sent. */
    private double setVolts(double volts, double batteryVolts) {
        double power = batteryVolts > 6.0 ? Range.clip(volts / batteryVolts, -1, 1) : 0;
        for (int i = 0; i < motors.length; i++) motors[i].setPower(power * axis.mix[i]);
        return power;
    }

    // ------------------------------------------------------------------ telemetry

    private void showRunning(Test test, double t, double volts, double batt, double position, double velocity) {
        telemetry.addData("Test", "%s %s", axis, test.label);
        telemetry.addData("Time (s)", "%.2f", t);
        telemetry.addData("volts", "%.2f", volts);
        telemetry.addData("battery", "%.2f", batt);
        telemetry.addData("position (" + axis.unit + ")", "%.1f", position);
        telemetry.addData("velocity (" + axis.unit + "/s)", "%.1f", velocity);
        telemetry.update();
    }

    private void showIdle() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        PoseSample p = readPose();
        telemetry.addData("Axis (dpad L/R)", "%s   [FORWARD / STRAFE / TURN]", axis);
        telemetry.addLine("HOLD  A: quasistatic +   B: quasistatic -   X: dynamic +   Y: dynamic -");
        telemetry.addLine("+ = forward / left / counter-clockwise. RELEASE stops the motors.");
        telemetry.addData("Battery", "%.2f V", battery.getVoltage());
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f deg", p.x, p.y, p.headingDeg);
        telemetry.addData("Files saved", filesSaved);
        telemetry.addData("Last", lastMessage);
        telemetry.update();
    }
}
