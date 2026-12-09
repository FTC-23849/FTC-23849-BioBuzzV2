package org.firstinspires.ftc.teamcode.opmode.Auto.pedro;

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
        c.frontLeftName.set("LF");
        c.frontRightName.set("RF");
        c.backLeftName.set("LB");
        c.backRightName.set("RB");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(3.0447688065175935);
        c.yPodOffset.set(3.9758411918099474);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3616808226660749);
                Controller secondaryTranslationalForward = Controller.proportional(0.13363139968554327);
                Controller primaryTranslationalLateral = Controller.proportional(0.5004241366693933);
                Controller secondaryTranslationalLateral = Controller.proportional(0.18489334692014112);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011668203846794619));
                c.brake.set(Controller.proportionalFeedforward(0.009917973269775426));

                c.headingFeedback.set(Controller.proportional(0.5)); //6.07736437441545
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06525072210197685, 0.004192676844475095));

                c.linearBrakeCoefficients.set(Matrix.diag(0.11622419957223754, 0.07232816939843924));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014497333363715074, 0.0018890910661086338));

                c.maxAchievableForwardVelocity.set(81.58853263746686);
                c.maxAchievableStrafeVelocity.set(64.55645288486382);
                c.naturalForwardDeceleration.set(29.123092328648866);
                c.naturalStrafeDeceleration.set(65.84973148491565);
            }
    );

}