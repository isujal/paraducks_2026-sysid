package org.firstinspires.ftc.teamcode.newsubsystems;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.HOOD_INIT;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.HOOD_TRIM;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.HOOD_UP;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.SHOOTER_SLOW_VEL;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.SHOOTER_VELOCITY;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTele.TRACK_VEL_WRITE_TOL;

import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/*
 * SHOOTER for TeleOpV3. EXTENDS ShooterSS - ShooterSS itself is not changed.
 * Same states, hood, PIDF / voltage comp, isReadyToShoot(). One addition:
 *   onTarget = the speed for SHOOTER.ON, set every loop by the OpMode (speed table / table mode).
 *              NaN = use GlobalsTele.SHOOTER_VELOCITY (exactly like ShooterSS).
 * periodic() sends the speed only when it moved more than TRACK_VEL_WRITE_TOL (fewer hub writes),
 * and keeps the hood following GlobalsTele live (same as ShooterSS).
 */
public class SotmShooterSS extends ShooterSS {

    private final RobotHardware robot;

    public double onTarget = Double.NaN;
    private double sentHoodPos = Double.NaN;

    public SotmShooterSS(RobotHardware robot) {
        super(robot);
        this.robot = robot;
    }

    @Override
    public void updateState(SHOOTER state) {
        super.updateState(state);                       // sends the preset
        double want = wanted();
        if (state == SHOOTER.ON && want != target) send(want);
    }

    @Override
    public void updateState(HOOD state) {
        super.updateState(state);
        sentHoodPos = hoodPos(state);
    }

    @Override
    public void periodic() {
        v1 = robot.shooter1.getVelocity();
        v2 = robot.shooter2.getVelocity();
        velocity = (v1 + v2) / 2;

        double want = wanted();
        boolean moved = shooter == SHOOTER.ON ? Math.abs(want - target) > TRACK_VEL_WRITE_TOL : want != target;
        if (shooter != SHOOTER.OFF && moved) send(want);

        if (hood != null) {
            double h = hoodPos(hood);
            if (h != sentHoodPos) { sentHoodPos = h; robot.hood.setPosition(h); }
        }
        updatePIDF();
    }

    private double wanted() {
        switch (shooter) {
            case ON:   return Double.isNaN(onTarget) ? SHOOTER_VELOCITY : onTarget;
            case IDLE: return SHOOTER_SLOW_VEL;
            default:   return 0;
        }
    }

    private void send(double vel) {
        target = vel;
        robot.shooter1.setVelocity(vel);
        robot.shooter2.setVelocity(vel);
    }

    private static double hoodPos(HOOD s) {
        return Range.clip((s == HOOD.UP ? HOOD_UP : HOOD_INIT) + HOOD_TRIM, 0, 1);
    }
}
