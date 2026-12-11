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
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("LFD");
        c.frontRightName.set("RFD");
        c.backLeftName.set("LBD");
        c.backRightName.set("RBD");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(1.7821396054245355);
        c.yPodOffset.set(-7.301445908433809);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.2932700023297488);
                Controller secondaryTranslationalForward = Controller.proportional(0.10835542954205639);
                Controller primaryTranslationalLateral = Controller.proportional(0.3894443238476822);
                Controller secondaryTranslationalLateral = Controller.proportional(0.14388927151773268);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.02035720340193475));
                c.brake.set(Controller.proportionalFeedforward(0.017303622891644537));

                c.headingFeedback.set(Controller.proportional(5.877236425691867));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0407779624171204, 0.005531093279672134));

                c.linearBrakeCoefficients.set(Matrix.diag(0.032538691277598515, 0.08480999853676155));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0019986952093406056, 4.046167202034092E-4));

                c.maxAchievableForwardVelocity.set(55.09470196936047);
                c.maxAchievableStrafeVelocity.set(46.36028275606108);
                c.naturalForwardDeceleration.set(50.213580907777875);
                c.naturalStrafeDeceleration.set(87.21020807385888);
            }
    );
}