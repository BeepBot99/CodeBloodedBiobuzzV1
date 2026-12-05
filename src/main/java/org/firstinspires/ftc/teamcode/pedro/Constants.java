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

public class Constants {
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-2.905093215581939);
        c.yPodOffset.set(-6.420843169445128);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static MecanumConfig drivetrainConfig = new MecanumConfig(
            c -> {
                c.frontLeftName.set("frontLeft");
                c.backLeftName.set("backLeft");
                c.frontRightName.set("frontRight");
                c.backRightName.set("backRight");
                c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
                c.manualBrakeMode.set(true);
            }
    );

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.43762983189119353);
                Controller secondaryTranslationalForward = Controller.proportional(0.16169252919932223);
                Controller primaryTranslationalLateral = Controller.proportional(0.8641169924630923);
                Controller secondaryTranslationalLateral = Controller.proportional(0.31926813908382606);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01268223527517308));
                c.brake.set(Controller.proportionalFeedforward(0.010779899983897117));

                c.headingFeedback.set(Controller.proportional(3.910710796788865));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07917363524188191, 0.006203357656854849));

                c.linearBrakeCoefficients.set(Matrix.diag(0.1390558227817743, 0.08071515318386521));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013706449818234438, 0.00187479512408152));

                c.maxAchievableForwardVelocity.set(78.15473914156871);
                c.maxAchievableStrafeVelocity.set(59.486500704879106);
                c.naturalForwardDeceleration.set(35.57491547244888);
                c.naturalStrafeDeceleration.set(70.87864685027328);

                c.headingDriveRatio.set(1.0);
            }
    );


    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(new PinpointLocalizer(hardwareMap, localizerConfig), new Mecanum(hardwareMap, drivetrainConfig), new Foresight(foresightConfig));
    }
}