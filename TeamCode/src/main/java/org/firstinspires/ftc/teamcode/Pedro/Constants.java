package org.firstinspires.ftc.teamcode.Pedro;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
            new PinpointLocalizer(h, localizerConfig),
            new Mecanum(h, drivetrainConfig),
            new Foresight(foresightConfig));
        //return null;
    }
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("left_front_drive");
        c.frontRightName.set("right_front_drive");
        c.backLeftName.set("left_back_drive");
        c.backRightName.set("right_back_drive");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(0.1146618493898647);
        c.yPodOffset.set(-6.873504758819821);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
        c -> {
            Controller primaryTranslationalForward = Controller.proportional(0.21175855199626417);
            Controller secondaryTranslationalForward = Controller.proportional(0.0782391266699);
            Controller primaryTranslationalLateral = Controller.proportional(0.28458180058136023);
            Controller secondaryTranslationalLateral = Controller.proportional(0.10514537114905315);

            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

            c.coast.set(Controller.proportionalFeedforward(0.016746127296763308));
            c.brake.set(Controller.proportionalFeedforward(0.014234208202248811));

            c.headingFeedback.set(Controller.proportional(3.9406283567269416));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0501211497453453, 0.003083472625810269));

            c.linearBrakeCoefficients.set(Matrix.diag(0.06741133751252955, 0.05302558185378159));
            c.quadraticBrakeCoefficients.set(Matrix.diag(9.580644078756611E-4, 0.0013847203892690212));

            c.maxAchievableForwardVelocity.set(60.26290457971013);
            c.maxAchievableStrafeVelocity.set(50.62249359806786);
            c.naturalForwardDeceleration.set(32.7127846531242);
            c.naturalStrafeDeceleration.set(58.02991230028748);
        }
    );
}
