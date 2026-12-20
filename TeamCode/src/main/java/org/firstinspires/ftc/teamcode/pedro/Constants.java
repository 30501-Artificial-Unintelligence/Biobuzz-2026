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
        return new Follower(new PinpointLocalizer(h, localizerConfig), new Mecanum(h, drivetrainConfig), new Foresight(foresightConfig));

    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeft");
        c.frontRightName.set("frontRight");
        c.backLeftName.set("backLeft");
        c.backRightName.set("backRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-74.45);   // Forward pod: 98.5 mm RIGHT of center
        c.yPodOffset.set(-0.0);   // Strafe pod: 18 mm BEHIND center
        c.offsetUnits.set(DistanceUnit.MM);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3330279735329475);
                Controller secondaryTranslationalForward = Controller.proportional(0.12304493754908213);
                Controller primaryTranslationalLateral = Controller.proportional(0.5514598926157135);
                Controller secondaryTranslationalLateral = Controller.proportional(0.2037496950417919);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011777973176097623));
                c.brake.set(Controller.proportionalFeedforward(0.01001127719968298));

                c.headingFeedback.set(Controller.proportional(4.986145880702299));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06766805190002509, 0.006234950406800163));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10108633954181019, 0.0692766682104481));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002489032335561284, 0.002222772097791024));

                c.maxAchievableForwardVelocity.set(80.84463598594425);
                c.maxAchievableStrafeVelocity.set(62.52746849690833);
                c.naturalForwardDeceleration.set(26.548062475998304);
                c.naturalStrafeDeceleration.set(72.36328689963533);
            }
    );
}
