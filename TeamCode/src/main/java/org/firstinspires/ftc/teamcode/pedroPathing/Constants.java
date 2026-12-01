package org.firstinspires.ftc.teamcode.pedroPathing;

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

/**
 * Pedro Pathing v3.0 Constants configuration for Mecanum drivetrain, goBilda Pinpoint, and Foresight algorithm.
 */
@SuppressWarnings("unused")
public class Constants {

    // Absolute Centre-of-Hive field-position values for 4 hives in 2 alliance groups (converted from inches to meters)
    // Blue Alliance Hives
    public static double BLUE_HIVE_1_CENTER_X_METERS = 84.02 * 0.0254; // 84.02 inches (2.134108 m)
    public static double BLUE_HIVE_1_CENTER_Y_METERS = 83.92 * 0.0254; // 83.92 inches (2.131568 m)
    public static double BLUE_HIVE_2_CENTER_X_METERS = 84.26 * 0.0254; // 84.26 inches (2.140204 m)
    public static double BLUE_HIVE_2_CENTER_Y_METERS = 57.03 * 0.0254; // 57.03 inches (1.448562 m)

    // Red Alliance Hives
    public static double RED_HIVE_1_CENTER_X_METERS = 57.56 * 0.0254; // 57.56 inches (1.462024 m)
    public static double RED_HIVE_1_CENTER_Y_METERS = 57.53 * 0.0254; // 57.53 inches (1.461262 m)
    public static double RED_HIVE_2_CENTER_X_METERS = 57.38 * 0.0254; // 57.38 inches (1.457452 m)
    public static double RED_HIVE_2_CENTER_Y_METERS = 84.71 * 0.0254; // 84.71 inches (2.151634 m)

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("front_left_drive");
        c.frontRightName.set("front_right_drive");
        c.backLeftName.set("back_left_drive");
        c.backRightName.set("back_right_drive");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("odometry");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(6.170797272929995);
        c.yPodOffset.set(-5.420950942152128);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.2857196083309749);
                Controller secondaryTranslationalForward = Controller.proportional(0.10556576070975277);
                Controller primaryTranslationalLateral = Controller.proportional(0.36424652114761097);
                Controller secondaryTranslationalLateral = Controller.proportional(0.13457935671774476);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.017493994037270713));
                c.brake.set(Controller.proportionalFeedforward(0.014869894931680106));

                c.headingFeedback.set(Controller.proportional(5.119954817100965));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04793185482810358, 0.00358021810791746));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08410291318291885, 0.05314505894194591));
                c.quadraticBrakeCoefficients.set(Matrix.diag(8.356367353321122E-4, 0.0016042228370396414));

                c.maxAchievableForwardVelocity.set(63.173927091166284);
                c.maxAchievableStrafeVelocity.set(51.325524685086044);
                c.naturalForwardDeceleration.set(30.663849486088523);
                c.naturalStrafeDeceleration.set(66.85577654306778);
            }
    );

    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(
            new PinpointLocalizer(hardwareMap, localizerConfig),
            new Mecanum(hardwareMap, drivetrainConfig),
            new Foresight(foresightConfig)
        );
    }
}
