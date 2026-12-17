package org.firstinspires.ftc.teamcode.pedro.validation;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Pinpoint Yaw Calibrator
 * (From Pre-season Quickstart testcodes, moved to FTCLib CommandOpMode. Logic unchanged.
 *  The Pinpoint name now comes from Constants.localizerConfig, so it can't drift from the drive code.)
 *
 * Spin the robot BY HAND a known number of full turns and this OpMode
 * tells you how far off the Pinpoint's heading is, and what yawScalar fixes it.
 *
 * NOTE: setYawScalar() here only lasts until the Pinpoint loses power, and Pedro's
 * PinpointConfig has no yaw scalar setting. To USE a calibrated scalar in auto/teleop
 * it must be set in code after Constants.create() (not done yet).
 *
 * Controls (gamepad1):
 *   A            zero the heading counter and start a run
 *   B            stop the run and record it (direction detected automatically)
 *   DPAD UP/DOWN change how many turns you are going to spin (default 10)
 *   RIGHT BUMPER apply the suggested scalar (then do a verification run)
 *   LEFT BUMPER  restore the factory scalar
 *   Y            recalibrate the IMU (robot must be completely still!)
 *
 * Stationary drift test: press A, don't touch the robot, watch "deg/s".
 */
@TeleOp(name = "Pinpoint Yaw Calibrator", group = "Validation")
public class PinpointYawCalibrator extends CommandOpMode {

    private GoBildaPinpointDriver pinpoint;

    private final Gamepad currentGamepad1 = new Gamepad();
    private final Gamepad previousGamepad1 = new Gamepad();

    // Heading unwrapping: the Pinpoint heading wraps at +/-180,
    // so we add up the small change each loop instead.
    private double lastRawHeading = 0;
    private double totalHeading = 0;      // degrees since A was pressed
    private long runStartTime = 0;
    private boolean running = false;
    private boolean started = false;

    private int turns = 10;
    private double factoryScalar;

    // Results. NaN means "not recorded yet".
    private double cwScalar = Double.NaN;   // scalar that would fix the CW run
    private double ccwScalar = Double.NaN;  // scalar that would fix the CCW run
    private double cwErrorPct = Double.NaN;
    private double ccwErrorPct = Double.NaN;
    private String lastMessage = "Press A, spin, press B";

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());

        telemetry.addLine("Calibrating IMU - DO NOT TOUCH THE ROBOT");
        telemetry.update();
        pinpoint.resetPosAndIMU();
        sleep(500);

        // Read BEFORE changing anything. This is your base value.
        factoryScalar = pinpoint.getYawScalar();

        telemetry.addData("Factory yaw scalar", "%.6f", factoryScalar);
        telemetry.addLine("Ready. Press START.");
        telemetry.update();
    }

    @Override
    public void run() {
        super.run();
        if (!started) {          // first loop after START
            pinpoint.update();
            lastRawHeading = pinpoint.getHeading(AngleUnit.DEGREES);
            zeroCounter();
            started = true;
        }

        previousGamepad1.copy(currentGamepad1);
        currentGamepad1.copy(gamepad1);

        updateHeading();
        handleButtons();
        showTelemetry();
    }

    /** Adds this loop's heading change to the running total. */
    private void updateHeading() {
        pinpoint.update();
        double raw = pinpoint.getHeading(AngleUnit.DEGREES);

        double delta = raw - lastRawHeading;
        // If the reading jumped across +/-180, undo the jump
        if (delta > 180) delta -= 360;
        if (delta < -180) delta += 360;

        totalHeading += delta;
        lastRawHeading = raw;
    }

    private void zeroCounter() {
        totalHeading = 0;
        runStartTime = System.nanoTime();
    }

    private boolean pressed(boolean now, boolean before) {
        return now && !before;
    }

    private void handleButtons() {
        // A: start a run
        if (pressed(currentGamepad1.a, previousGamepad1.a)) {
            zeroCounter();
            running = true;
            lastMessage = "Run started - spin " + turns + " turns, then press B";
        }

        // B: record the run
        if (pressed(currentGamepad1.b, previousGamepad1.b) && running) {
            recordRun();
            running = false;
        }

        // DPAD: number of turns
        if (pressed(currentGamepad1.dpad_up, previousGamepad1.dpad_up) && !running) {
            turns = Math.min(turns + 1, 20);
        }
        if (pressed(currentGamepad1.dpad_down, previousGamepad1.dpad_down) && !running) {
            turns = Math.max(turns - 1, 1);
        }

        // RIGHT BUMPER: apply suggested scalar
        if (pressed(currentGamepad1.right_bumper, previousGamepad1.right_bumper)) {
            double suggested = suggestedScalar();
            if (Double.isNaN(suggested)) {
                lastMessage = "Record a CW and a CCW run first";
            } else {
                pinpoint.setYawScalar(suggested);
                lastMessage = String.format("Applied %.6f - now do a verification run", suggested);
            }
        }

        // LEFT BUMPER: back to factory
        if (pressed(currentGamepad1.left_bumper, previousGamepad1.left_bumper)) {
            pinpoint.setYawScalar(factoryScalar);
            lastMessage = "Restored factory scalar";
        }

        // Y: recalibrate IMU
        if (pressed(currentGamepad1.y, previousGamepad1.y)) {
            telemetry.addLine("Recalibrating IMU - DO NOT TOUCH");
            telemetry.update();
            pinpoint.recalibrateIMU();
            sleep(500);
            pinpoint.update();
            lastRawHeading = pinpoint.getHeading(AngleUnit.DEGREES);
            zeroCounter();
            running = false;
            lastMessage = "IMU recalibrated";
        }
    }

    private void recordRun() {
        double measured = Math.abs(totalHeading);
        double actual = turns * 360.0;

        if (measured < 90) {
            lastMessage = "Run too small - did you spin the robot?";
            return;
        }

        // The scalar active DURING this run is the base for the correction.
        // (This way verification runs after applying a new scalar still make sense.)
        double base = pinpoint.getYawScalar();
        double newScalar = base * (actual / measured);
        double errorPct = (measured - actual) / actual * 100.0;

        // FTC convention: counter-clockwise is positive heading
        if (totalHeading > 0) {
            ccwScalar = newScalar;
            ccwErrorPct = errorPct;
            lastMessage = String.format("CCW recorded: measured %.1f of %.0f deg", measured, actual);
        } else {
            cwScalar = newScalar;
            cwErrorPct = errorPct;
            lastMessage = String.format("CW recorded: measured %.1f of %.0f deg", measured, actual);
        }
    }

    /** Average of the CW and CCW results, or NaN if one is missing. */
    private double suggestedScalar() {
        if (Double.isNaN(cwScalar) || Double.isNaN(ccwScalar)) return Double.NaN;
        return (cwScalar + ccwScalar) / 2.0;
    }

    private void showTelemetry() {
        double seconds = (System.nanoTime() - runStartTime) / 1e9;
        double rate = seconds > 0 ? totalHeading / seconds : 0;

        telemetry.addLine(lastMessage);
        telemetry.addLine();

        telemetry.addData("Turns to spin", "%d  (DPAD)", turns);
        telemetry.addData("Run active", running);
        telemetry.addData("Heading counted", "%.2f deg  (%.3f turns)", totalHeading, totalHeading / 360.0);
        telemetry.addData("Average rate", "%.3f deg/s  (still robot = drift)", rate);
        telemetry.addLine();

        telemetry.addData("Factory scalar", "%.6f", factoryScalar);
        telemetry.addData("Active scalar", "%.6f", (double) pinpoint.getYawScalar());
        telemetry.addLine();

        telemetry.addData("CW error", fmtPct(cwErrorPct));
        telemetry.addData("CCW error", fmtPct(ccwErrorPct));
        telemetry.addData("CW scalar", fmtScalar(cwScalar));
        telemetry.addData("CCW scalar", fmtScalar(ccwScalar));

        double suggested = suggestedScalar();
        telemetry.addData("SUGGESTED scalar", fmtScalar(suggested));

        // Pure scale error: CW and CCW errors have the same size and sign
        // (both under-read, or both over-read). If they disagree, the
        // scalar alone won't fix it - check mounting, bias, vibration.
        if (!Double.isNaN(cwErrorPct) && !Double.isNaN(ccwErrorPct)) {
            double mismatch = Math.abs(cwErrorPct - ccwErrorPct);
            if (mismatch > 0.3) {
                telemetry.addLine("WARNING: CW and CCW disagree by "
                        + String.format("%.2f%%", mismatch)
                        + " - not pure scale error. Check bias/mount.");
            } else {
                telemetry.addLine("CW/CCW agree - scale error, scalar will fix it.");
            }
        }

        telemetry.update();
    }

    private String fmtPct(double v) {
        return Double.isNaN(v) ? "-" : String.format("%+.3f %%", v);
    }

    private String fmtScalar(double v) {
        return Double.isNaN(v) ? "-" : String.format("%.6f", v);
    }
}
