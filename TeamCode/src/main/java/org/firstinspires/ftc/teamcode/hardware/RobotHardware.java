package org.firstinspires.ftc.teamcode.hardware;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.logging.RobotLogger;

import java.util.List;

public class RobotHardware {
    public List<LynxModule> allHubs;
    //TODO =====    INTAKE    =====
    public DcMotorEx intake; //EH-01
    public DcMotorEx feeder; //EH-02
    public ServoImplEx intakeDeploy; //CH-00
    public ServoImplEx flowerRamp;   //CH-01

    //TODO =====    FEEDER LOCK    =====
    public ServoImplEx feedLock;

    //TODO =====     SHOOTER    =====
    public DcMotorEx shooter1;  //EH-00
    public DcMotorEx shooter2;  //EH-O3

    //TODO =====    TURRET    =====
    public ServoImplEx turret1;
    public ServoImplEx turret2;

    //TODO =====    HOOD    =====
    public ServoImplEx hood;

    //TODO =====    BEAM BREAKERS    =====
    public DigitalChannel b1_intake;
    public DigitalChannel b2_intake;
    public DigitalChannel b3_feeder;
    public DigitalChannel b4_feeder;
    public DigitalChannel b5_feedlock;


    //TODO =====    COLOR SENSOR    =====
//    public RevColorSensorV3 colorSensor;

    // Camera / Limelight are NOT here: see hardware/VisionHardware (created only in OpModes that need vision).

    //TODO =====  ALLIANCE  =====
    public enum Alliance { RED, BLUE }
    public static Alliance alliance = Alliance.RED; // static so auto's choice carries into teleop

    public static boolean isRed() { return alliance == Alliance.RED; }
    public static void toggleAlliance() { alliance = isRed() ? Alliance.BLUE : Alliance.RED; }
    public static Alliance getAlliance() {
        return alliance;
    }
    /** Robot pose saved at the end of auto (null = no auto ran since the app started). */
    public static Pose currentPose = null;

    public static void setAlliance(Alliance newAlliance) {
        alliance = newAlliance;
    }

    //TODO =====  GAMEPADS (for toggles)  =====
    public final Gamepad currentGamepad1 = new Gamepad();
    public final Gamepad currentGamepad2 = new Gamepad();
    public final Gamepad previousGamepad1 = new Gamepad();
    public final Gamepad previousGamepad2 = new Gamepad();

    //TODO =====  VOLTAGE + LOOP TIME  =====
    public VoltageSensor voltageSensor;
    public double voltage = 12;
    public double loopTimeMs = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();

    public boolean enabled = false;
    private HardwareMap hardwareMap ;

    public static RobotHardware instance = null;

    public static RobotHardware getInstance() {
        if (instance == null) {
            instance = new RobotHardware();
        }
        instance.enabled = true;
        return instance;
    }

    public void init(HardwareMap hardwareMap) {

        this.hardwareMap = hardwareMap;
        allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        //TODO =====    INTAKE    =====
        intake = hardwareMap.get(DcMotorEx.class, "intake"); //EH-01
        feeder = hardwareMap.get(DcMotorEx.class, "feeder"); //EH-02
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        feeder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        feeder.setDirection(DcMotorSimple.Direction.REVERSE );
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        feeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intakeDeploy = hardwareMap.get(ServoImplEx.class, "intakeDeploy");  //CH-00
        flowerRamp = hardwareMap.get(ServoImplEx.class, "flowerRamp");  //CH-01

        //TODO =====     SHOOTER    =====
        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1"); //EH-00
        shooter1.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        shooter1.setVelocityPIDFCoefficients(P, I, D, F);

        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2"); //EH-0 3
        shooter2.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        shooter2.setVelocityPIDFCoefficients(P, I, D, F);

        //TODO =====    TURRET    =====
        turret1 = hardwareMap.get(ServoImplEx.class, "turret1");  //CH-02
        turret2 = hardwareMap.get(ServoImplEx.class, "turret2");  //CH-03

        //TODO =====    HOOD    =====
        hood = hardwareMap.get(ServoImplEx.class, "hood");  //EH-00

        //TODO =====    FEEDER LOCK    =====
        feedLock = hardwareMap.get(ServoImplEx.class, "feedLock"); //CH-04

        //TODO =====  BEAM BREAKERS  =====
        b1_intake = hardwareMap.get(DigitalChannel.class, "b1");  //CH-00
        b2_intake = hardwareMap.get(DigitalChannel.class, "b2");  //CH-01
        b3_feeder = hardwareMap.get(DigitalChannel.class, "b3");  //CH-02
        b4_feeder = hardwareMap.get(DigitalChannel.class, "b4");  //CH-03
        b5_feedlock = hardwareMap.get(DigitalChannel.class, "b5");  //CH-04

        //TODO =====    COLOR SENSOR    =====
//        colorSensor = hardwareMap.get(RevColorSensorV3.class, "color sensor");

        //TODO ==== VOLTAGE SENSOR ========
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        RobotLogger.begin(this, hardwareMap);   // always-on log: starts at START, ends at STOP
    }

    /** Call once per loop, at the top. Writes the log row for the loop that just ended, then clears. */
    public void clearBulkCache() {
        RobotLogger.tick();                      // end-of-loop row from the cache the last loop filled
        if (allHubs == null) return;

        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }

    /** Updates loop time and voltage. Call robot.clearBulkCache() separately. */
    public void update() {
        loopTimeMs = loopTimer.milliseconds();
        loopTimer.reset();
        voltage = voltageSensor.getVoltage();
    }

    /** Call once per loop, before reading buttons. */
    public void readGamepads(Gamepad gamepad1, Gamepad gamepad2) {
        previousGamepad1.copy(currentGamepad1);
        previousGamepad2.copy(currentGamepad2);
        currentGamepad1.copy(gamepad1);
        currentGamepad2.copy(gamepad2);
    }

    /** True only on the loop the button goes down. */
    public static boolean pressed(boolean now, boolean last) { return now && !last; }

    /** Beam breakers read false when something is blocking them. */
    public static boolean blocked(DigitalChannel beam) { return !beam.getState(); }

    /** Sets heading to 0 and keeps x/y. Use for field-centric drive. */
    public static void resetYaw(Follower follower) {
        Pose p = follower.pose();
        follower.setPose(new Pose(p.x(), p.y(), 0));
    }

    /** Re-applies the PIDF values from Globals, so Panels edits take effect. */
    public void applyShooterPIDF() {
        shooter1.setVelocityPIDFCoefficients(GlobalsTele.Internal_kP, GlobalsTele.Internal_kI,GlobalsTele.Internal_kD,GlobalsTele.Internal_kF);
        shooter2.setVelocityPIDFCoefficients(GlobalsTele.Internal_kP, GlobalsTele.Internal_kI,GlobalsTele.Internal_kD,GlobalsTele.Internal_kF);
    }

    /** Stops every motor. Use at the end of an auto or in an emergency. */
    public void stopAll() {
        intake.setPower(0);
        feeder.setPower(0);
        shooter1.setVelocity(0);
        shooter2.setVelocity(0);
    }

    /** Scales a motor power so it acts the same at low battery. */
    public double voltageComp(double power) { return power * 12.5 / voltage; }

    public double amps(DcMotorEx motor) { return motor.getCurrent(CurrentUnit.AMPS); }

    public boolean isEmpty() {
        return  b1_intake.getState() &&
                b2_intake.getState() &&
                b3_feeder.getState() &&
                b4_feeder.getState() &&
                b5_feedlock.getState();
    }
}
