package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.BooleanSupplier;

/*
 * Waits for a sensor condition (from TIS2025 Eureka2027_BioBuzz Commands/WaitForSensorCommand).
 *
 *   new WaitForSensorCommand(() -> robot.isB2Broken())               until true, no timeout
 *   new WaitForSensorCommand(cond, 2000, 70)                         true for 70 ms, at most 2 s
 *   new WaitForSensorCommand(cond, timeoutMs, debounceMs, waitForFalse, triggerOnChange)
 *
 * timeoutMs 0 = no timeout. debounceMs = the condition must stay met this long (noisy beams).
 * A sensor that throws is read as false, so a loose wire never crashes the OpMode.
 */
public class WaitForSensorCommand extends CommandBase {

    private final BooleanSupplier condition;
    private final long timeoutMs;
    private final long debounceMs;
    private final boolean waitForFalse;
    private final boolean triggerOnChange;

    private boolean lastState;
    private final ElapsedTime runTimer = new ElapsedTime();
    private final ElapsedTime debounceTimer = new ElapsedTime();

    public WaitForSensorCommand(BooleanSupplier condition) {
        this(condition, 0, 0, false, false);
    }

    public WaitForSensorCommand(BooleanSupplier condition, long timeoutMs) {
        this(condition, timeoutMs, 0, false, false);
    }

    public WaitForSensorCommand(BooleanSupplier condition, long timeoutMs, long debounceMs) {
        this(condition, timeoutMs, debounceMs, false, false);
    }

    public WaitForSensorCommand(BooleanSupplier condition, long timeoutMs, long debounceMs,
                                boolean waitForFalse, boolean triggerOnChange) {
        this.condition = condition;
        this.timeoutMs = timeoutMs;
        this.debounceMs = debounceMs;
        this.waitForFalse = waitForFalse;
        this.triggerOnChange = triggerOnChange;
    }

    private boolean read() {
        try {
            return condition.getAsBoolean();
        } catch (Exception e) {
            return false;
        }
    }

    @Override
    public void initialize() {
        runTimer.reset();
        debounceTimer.reset();
        lastState = read();
    }

    @Override
    public boolean isFinished() {
        if (timeoutMs > 0 && runTimer.milliseconds() >= timeoutMs) return true;

        boolean value = read();
        if (triggerOnChange && value != lastState) return true;

        boolean met = waitForFalse ? !value : value;
        if (met) {
            return debounceTimer.milliseconds() >= debounceMs;
        }
        debounceTimer.reset();
        return false;
    }
}
