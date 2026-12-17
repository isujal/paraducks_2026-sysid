package org.firstinspires.ftc.teamcode.sysid;

/*
 * THE ONLY FILE TO CHANGE FOR A NEW ROBOT.
 * List every motor-driven mechanism to characterise. The SysId OpMode shows this list on the
 * Driver Station (dpad up/down to choose).
 *
 * Paraducks V2: names and directions copied from hardware/RobotHardware.java - keep them in sync.
 *   - Shooter: shooter1 (EH-00) + shooter2 (EH-03) on one flywheel, both REVERSE, both encoders
 *     read. The only closed-loop motor mechanism, so it is the one to characterise.
 *   - Drivetrain fl/fr/bl/br (+ pinpoint): tuned by Pedro Pathing's own tuners, not here.
 *   - intake / feeder: open-loop power, encoders never read.
 *   - turret1/2, hood, feedLock, intakeDeploy, flowerRamp: servos (no encoder to measure).
 *
 * Examples for a future mechanism (copy, fill in, uncomment):
 *
 *   SysIdMechanism.elevator("lift")
 *       .motors("liftLeft", "liftRight").reversed(false, true)
 *       .encoders("liftLeft")
 *       .units("in", 384.5 / (Math.PI * 1.5))     // 435 rpm goBILDA, 1.5 in spool
 *       .softLimits(0.5, 28.0),                   // inches; START THE OPMODE WITH THE LIFT DOWN
 *
 *   SysIdMechanism.arm("arm")
 *       .motors("arm").reversed(false)
 *       .encoders("arm")
 *       .units("deg", 1425.1 * 3.0 / 360.0)      // 117 rpm goBILDA, 3:1 external
 *       .armZeroDeg(-30)                          // arm hangs 30 deg below horizontal at start
 *       .softLimits(-25, 120),
 *
 * goBILDA Yellow Jacket ticks per output revolution: 6000 rpm 28 | 1150 rpm 145.1 |
 *   435 rpm 384.5 | 312 rpm 537.7 | 223 rpm 751.8 | 117 rpm 1425.1 | 60 rpm 2786.2
 * REV HD Hex (no gearbox) 28 | REV Core Hex 288
 */
public class SysIdRobotConfig {

    public static SysIdMechanism[] mechanisms() {
        return new SysIdMechanism[] {
                SysIdMechanism.flywheel("shooter")
                        .motors("shooter1", "shooter2")
                        .reversed(true, true)              // both REVERSE in RobotHardware
                        .encoders("shooter1", "shooter2")
                        .units("ticks", 1.0)               // ticks/s, same units as SHOOTER_VELOCITY
                        .maxVolts(12.0),
        };
    }
}
