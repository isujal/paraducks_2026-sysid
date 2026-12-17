package org.firstinspires.ftc.teamcode.sysid;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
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

import java.io.IOException;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/*
 * SYSID: CHARACTERISE - records the data the laptop needs to fit kS, kV, kA (+ kG / kCos).
 *
 * INIT:   dpad up/down picks the mechanism (list in SysIdRobotConfig). ELEVATOR / ARM: start
 *         the OpMode with the mechanism at its zero position - encoders are reset at START.
 * RUN:    HOLD a button to run a test. RELEASE = motors stop (dead-man). One hold = one file.
 *           A  quasistatic forward   (voltage ramps up slowly: RAMP_VOLTS_PER_SEC)
 *           X  dynamic forward       (sudden STEP_VOLTS)
 *           B  quasistatic reverse   (not for FLYWHEEL unless allowReverse(true))
 *           Y  dynamic reverse
 *         FLYWHEEL: after release, logging continues COAST_LOG_SECONDS while it coasts down.
 *
 * Recommended runs per mechanism (full battery, > 13.0 V):
 *   FLYWHEEL  3x A held until the voltage reaches ~10 V, 3x X held ~3 s
 *   ELEVATOR  3x A and 3x B (lift travels up / down), 3x X and 3x Y - soft limits stop each run
 *   ARM       same as ELEVATOR
 *
 * Live graphs: FTC Dashboard (http://192.168.43.1:8080/dash) shows volts, velocity, position.
 * Tunables live in Dashboard under "SysIdOpMode".
 */
@Config
@TeleOp(name = "SysId: Characterise", group = "SysId")
public class SysIdOpMode extends LinearOpMode {

    public static double RAMP_VOLTS_PER_SEC = 0.5;
    public static double STEP_VOLTS = 6.0;
    public static double COAST_LOG_SECONDS = 3.0;
    public static boolean LOG_CURRENT = true;      // current reads slow the loop slightly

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

    private List<LynxModule> hubs;
    private VoltageSensor battery;
    private SysIdMechanism mech;
    private DcMotorEx[] motors;
    private DcMotorEx[] encoders;
    private int filesSaved = 0;
    private String lastMessage = "No runs yet";

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        battery = hardwareMap.voltageSensor.iterator().next();

        SysIdMechanism[] mechs = SysIdRobotConfig.mechanisms();
        int index = 0;
        boolean lastUp = false;
        boolean lastDown = false;

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_up && !lastUp) index = (index + mechs.length - 1) % mechs.length;
            if (gamepad1.dpad_down && !lastDown) index = (index + 1) % mechs.length;
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;

            telemetry.addLine("Pick a mechanism (dpad up/down), then START");
            for (int i = 0; i < mechs.length; i++) {
                String problem = mechs[i].problem();
                telemetry.addLine((i == index ? "> " : "  ") + mechs[i].name + "  [" + mechs[i].type + "]"
                        + (problem != null ? "  CONFIG ERROR: " + problem : ""));
            }
            if (mechs[index].type == SysIdMechanism.Type.ELEVATOR || mechs[index].type == SysIdMechanism.Type.ARM) {
                telemetry.addLine("Mechanism must be at its ZERO position now - encoders reset at START");
            }
            telemetry.addData("Battery", "%.2f V (want > 13.0 V)", battery.getVoltage());
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) return;

        mech = mechs[index];
        String problem = mech.problem();
        if (problem != null) {
            telemetry.addLine("CONFIG ERROR: " + problem);
            telemetry.addLine("Fix SysIdRobotConfig and redeploy.");
            telemetry.update();
            while (opModeIsActive()) sleep(50);
            return;
        }
        setUpMotors();

        try {
            while (opModeIsActive()) {
                Test test = heldTest();
                if (test != null) {
                    runTest(test);
                } else {
                    showIdle();
                }
            }
        } finally {
            setVolts(0, battery.getVoltage());
        }
    }

    // ------------------------------------------------------------------ setup

    private void setUpMotors() {
        motors = new DcMotorEx[mech.motorNames.length];
        for (int i = 0; i < motors.length; i++) {
            DcMotorEx m = hardwareMap.get(DcMotorEx.class, mech.motorNames[i]);
            m.setDirection(mech.reversed[i] ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // raw power; encoder is still read
            m.setZeroPowerBehavior(mech.type == SysIdMechanism.Type.FLYWHEEL
                    ? DcMotor.ZeroPowerBehavior.FLOAT : DcMotor.ZeroPowerBehavior.BRAKE);
            m.setPower(0);
            motors[i] = m;
        }
        encoders = new DcMotorEx[mech.encoderNames.length];
        for (int i = 0; i < encoders.length; i++) {
            encoders[i] = hardwareMap.get(DcMotorEx.class, mech.encoderNames[i]);
        }
    }

    // ------------------------------------------------------------------ tests

    private Test heldTest() {
        if (gamepad1.a) return Test.QUASISTATIC_FORWARD;
        if (gamepad1.x) return Test.DYNAMIC_FORWARD;
        if (mech.allowReverse && gamepad1.b) return Test.QUASISTATIC_REVERSE;
        if (mech.allowReverse && gamepad1.y) return Test.DYNAMIC_REVERSE;
        return null;
    }

    private boolean stillHeld(Test test) {
        switch (test) {
            case QUASISTATIC_FORWARD: return gamepad1.a;
            case DYNAMIC_FORWARD: return gamepad1.x;
            case QUASISTATIC_REVERSE: return gamepad1.b;
            case DYNAMIC_REVERSE: return gamepad1.y;
            default: return false;
        }
    }

    private void runTest(Test test) {
        String[] columns = columns();
        Map<String, String> meta = new LinkedHashMap<>();
        meta.put("mechanism", mech.name);
        meta.put("type", mech.type.name());
        meta.put("test", test.label);
        meta.put("unit", mech.unit);
        meta.put("ticks_per_unit", Double.toString(mech.ticksPerUnit));
        meta.put("arm_zero_deg", Double.toString(mech.armZeroDeg));
        meta.put("ramp_volts_per_sec", Double.toString(RAMP_VOLTS_PER_SEC));
        meta.put("step_volts", Double.toString(STEP_VOLTS));
        meta.put("motors", join(mech.motorNames));

        SysIdLogger log;
        try {
            log = new SysIdLogger(mech.name, test.label, meta, columns);
        } catch (IOException e) {
            lastMessage = "Could not open log file: " + e.getMessage();
            waitForRelease(test);
            return;
        }

        ElapsedTime clock = new ElapsedTime();
        double lastT = 0;
        double[] row = new double[columns.length];
        String endReason = "button released";

        try {
            // ---- driven phase: while the button is held ----
            while (opModeIsActive() && stillHeld(test)) {
                Sample s = read();
                double t = clock.seconds();

                double volts = test.ramp ? test.sign * RAMP_VOLTS_PER_SEC * t : test.sign * STEP_VOLTS;
                volts = Range.clip(volts, -mech.maxVolts, mech.maxVolts);
                if (pastSoftLimit(s.position, volts)) {
                    volts = 0;
                    endReason = "soft limit reached";
                }
                double power = setVolts(volts, s.battery);

                fillRow(row, t, t - lastT, volts, power, s);
                log.row(row);
                lastT = t;
                showRunning(test, t, volts, s);

                if (endReason.equals("soft limit reached")) break;
            }
            setVolts(0, battery.getVoltage());

            // ---- coast phase (FLYWHEEL only): motors off, keep logging ----
            if (mech.type == SysIdMechanism.Type.FLYWHEEL) {
                double coastStart = clock.seconds();
                while (opModeIsActive() && clock.seconds() - coastStart < COAST_LOG_SECONDS) {
                    Sample s = read();
                    double t = clock.seconds();
                    fillRow(row, t, t - lastT, 0, 0, s);
                    log.row(row);
                    lastT = t;
                    showRunning(test, t, 0, s);
                }
            }
        } catch (IOException e) {
            endReason = "write error: " + e.getMessage();
        } finally {
            setVolts(0, battery.getVoltage());
            try {
                log.close();
                filesSaved++;
                lastMessage = String.format(Locale.US, "Saved %s (%s, %.1f s)",
                        log.file.getName(), endReason, lastT);
            } catch (IOException e) {
                lastMessage = "Could not close log file: " + e.getMessage();
            }
        }
        waitForRelease(test);
    }

    private boolean pastSoftLimit(double position, double volts) {
        return (volts > 0 && position >= mech.maxPosition) || (volts < 0 && position <= mech.minPosition);
    }

    private void waitForRelease(Test test) {
        while (opModeIsActive() && stillHeld(test)) {
            showIdle();
        }
    }

    // ------------------------------------------------------------------ hardware

    private static class Sample {
        double battery;
        double position;
        double velocity;
        double[] encVelocity;
        double[] current;
    }

    private Sample read() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        Sample s = new Sample();
        s.battery = battery.getVoltage();
        s.encVelocity = new double[encoders.length];
        double posSum = 0;
        double velSum = 0;
        for (int i = 0; i < encoders.length; i++) {
            double sign = mech.encoderReversed[i] ? -1 : 1;
            double pos = sign * encoders[i].getCurrentPosition() / mech.ticksPerUnit;
            double vel = sign * encoders[i].getVelocity() / mech.ticksPerUnit;
            s.encVelocity[i] = vel;
            posSum += pos;
            velSum += vel;
        }
        s.position = posSum / encoders.length;
        s.velocity = velSum / encoders.length;
        s.current = new double[LOG_CURRENT ? motors.length : 0];
        for (int i = 0; i < s.current.length; i++) {
            s.current[i] = motors[i].getCurrent(CurrentUnit.AMPS);
        }
        return s;
    }

    /** Commands a voltage, compensated for the battery. Returns the power actually sent. */
    private double setVolts(double volts, double batteryVolts) {
        double power = batteryVolts > 6.0 ? Range.clip(volts / batteryVolts, -1, 1) : 0;
        if (motors != null) {
            for (DcMotorEx m : motors) m.setPower(power);
        }
        return power;
    }

    // ------------------------------------------------------------------ logging

    private String[] columns() {
        int n = 8 + encoders.length + (LOG_CURRENT ? motors.length : 0);
        String[] c = new String[n];
        int k = 0;
        c[k++] = "t";
        c[k++] = "dt";
        c[k++] = "volts_cmd";
        c[k++] = "volts_applied";
        c[k++] = "battery";
        c[k++] = "power";
        c[k++] = "position";
        c[k++] = "velocity";
        for (String e : mech.encoderNames) c[k++] = "vel_" + e;
        if (LOG_CURRENT) for (String m : mech.motorNames) c[k++] = "amps_" + m;
        return c;
    }

    private void fillRow(double[] row, double t, double dt, double volts, double power, Sample s) {
        int k = 0;
        row[k++] = t;
        row[k++] = dt;
        row[k++] = volts;
        row[k++] = power * s.battery;   // what the motor actually got (after clipping)
        row[k++] = s.battery;
        row[k++] = power;
        row[k++] = s.position;
        row[k++] = s.velocity;
        for (double v : s.encVelocity) row[k++] = v;
        for (int i = 0; i < s.current.length && k < row.length; i++) row[k++] = s.current[i];
    }

    // ------------------------------------------------------------------ telemetry

    private void showRunning(Test test, double t, double volts, Sample s) {
        telemetry.addData("Test", test.label);
        telemetry.addData("Time (s)", "%.2f", t);
        telemetry.addData("volts", volts);
        telemetry.addData("battery", s.battery);
        telemetry.addData("position", s.position);
        telemetry.addData("velocity", s.velocity);
        telemetry.update();
    }

    private void showIdle() {
        Sample s = read();
        telemetry.addData("Mechanism", "%s [%s]", mech.name, mech.type);
        telemetry.addLine("HOLD  A: quasistatic fwd   X: dynamic fwd"
                + (mech.allowReverse ? "   B: quasistatic rev   Y: dynamic rev" : ""));
        telemetry.addLine("RELEASE stops the motors.");
        telemetry.addData("Battery", "%.2f V", s.battery);
        telemetry.addData("Position (" + mech.unit + ")", "%.1f", s.position);
        telemetry.addData("Velocity (" + mech.unit + "/s)", "%.1f", s.velocity);
        telemetry.addData("Files saved", filesSaved);
        telemetry.addData("Last", lastMessage);
        telemetry.update();
    }

    private static String join(String[] parts) {
        StringBuilder b = new StringBuilder();
        for (int i = 0; i < parts.length; i++) {
            if (i > 0) b.append('+');
            b.append(parts[i]);
        }
        return b.toString();
    }
}
