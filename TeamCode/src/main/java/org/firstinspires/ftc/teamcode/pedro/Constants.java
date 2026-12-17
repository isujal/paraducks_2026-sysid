package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.logging.RobotLogger;

public class Constants {
    public static Follower create(HardwareMap h) {
        Follower f = new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
        RobotLogger.watchFollower(f);   // pose + velocity in the always-on log
        return f;
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("fl");
        c.frontRightName.set("fr");
        c.backLeftName.set("bl");
        c.backRightName.set("br");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(3.344004012691468);
        c.yPodOffset.set(3.011601404673659);
//        c.xPodOffset.set(2.651144012691468);
//        c.yPodOffset.set(3.0779014046736592);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.24236485197391602);
                Controller secondaryTranslationalForward = Controller.proportional(0.08954733669624504);
                Controller primaryTranslationalLateral = Controller.proportional(0.3482880729822492);
                Controller secondaryTranslationalLateral = Controller.proportional(0.12868313653823202);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.00934277181344666));
                c.brake.set(Controller.proportionalFeedforward(0.007941356041429662));

                c.headingFeedback.set(Controller.proportional(3.6067659168789215));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07752373646325772, 0.003123497245110186));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08377394062752297, 0.06975942324848489));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.00267630025560486, 0.002200988519145979));

                c.maxAchievableForwardVelocity.set(93.64764514197061);
                c.maxAchievableStrafeVelocity.set(76.56622913336965);
                c.naturalForwardDeceleration.set(24.392671690092325);
                c.naturalStrafeDeceleration.set(54.9032442409665);
            }
    );

    public static ForesightConfig foresightConfig2 = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.2639697497224222);
                Controller secondaryTranslationalForward = Controller.proportional(0.09752976912081805);
                Controller primaryTranslationalLateral = Controller.proportional(0.36275758775181305);
                Controller secondaryTranslationalLateral = Controller.proportional(0.13402923561303054);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.009516894877764068));
                c.brake.set(Controller.proportionalFeedforward(0.008089360646099457));

                c.headingFeedback.set(Controller.proportional(3.7152783583945643));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05867845345347287, 0.005813254751786381));

                c.linearBrakeCoefficients.set(Matrix.diag(0.1355735224683068, 0.0763694185588959));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0017570996709113283, 0.0021385630567124446));

                c.maxAchievableForwardVelocity.set(92.03727606734485);
                c.maxAchievableStrafeVelocity.set(75.57199406261346);
                c.naturalForwardDeceleration.set(22.81722909546263);
                c.naturalStrafeDeceleration.set(55.785614925017605);
            }
    );

}