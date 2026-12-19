package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerLog;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.DriveLimiter;
import org.firstinspires.ftc.teamcode.config.Constants.Drive;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;

public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("fl");
        c.frontRightName.set("fr");
        c.backLeftName.set("bl");
        c.backRightName.set("br");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-2.4072699731743845);
        c.yPodOffset.set(-3.513643809514342);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.7093229072662816);
                Controller secondaryTranslationalForward = Controller.proportional(0.26207586077773803);
                Controller primaryTranslationalLateral = Controller.proportional(1.7628217310023147);
                Controller secondaryTranslationalLateral = Controller.proportional(0.6513155261411858);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.014422755014698693));
                c.brake.set(Controller.proportionalFeedforward(0.01225934176249389));

                c.headingFeedback.set(Controller.proportional(3.9532737154069655));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07631780979073627, 0.006144346903878516));

                c.linearBrakeCoefficients.set(Matrix.diag(0.13289273706891394, 0.11585513060341701));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0020598019408375507, 0.0011201866902642754));

                c.maxAchievableForwardVelocity.set(68.9915677395887);
                c.maxAchievableStrafeVelocity.set(46.455860436121654);
                c.naturalForwardDeceleration.set(42.29866851447241);
                c.naturalStrafeDeceleration.set(77.52407958576642);

                // in/s^2. Don't use maxAccelerationConstraint: it only asks for (current speed + accel * loop time),
                // which from standstill is too little power to move. Drive.AUTO_ACCEL limits acceleration instead.
                c.maxDecelerationConstraint.set(90.0);
            }
    );

    /** Latest pose of any Follower from create(), so TeleOp can continue where autonomous ended. TeleOps clear it. */
    public static volatile Pose lastPose = null;

    public static Follower create(HardwareMap h) {
        return new Follower(recordingLocalizer(h), limitedMecanum(h), new Foresight(foresightConfig));
        //return null;
    }

    private static PinpointLocalizer recordingLocalizer(HardwareMap h) {
        return new PinpointLocalizer(h, localizerConfig) {
            @Override
            public void update() {
                super.update();
                Pose p = state().pose();
                // A Pinpoint read error can give NaN; keep the last good pose.
                if (!Double.isNaN(p.x() + p.y() + p.heading())) lastPose = p;
            }
        };
    }

    /** Mecanum with acceleration limiting. The tuners use the plain Mecanum, so they measure the real robot. */
    private static Mecanum limitedMecanum(HardwareMap h) {
        return new Mecanum(h, drivetrainConfig) {
            private final DriveLimiter limiter = new DriveLimiter();

            @Override
            public void drive(DrivePowers powers, boolean manual) {
                // In auto, cutting power is effectively unlimited (1e6): late braking would overshoot the path.
                limiter.limit(powers.forward(), powers.strafe(), powers.turn(),
                        manual ? Drive.ACCEL : Drive.AUTO_ACCEL,
                        manual ? Drive.DECEL : 1e6);
                super.drive(new DrivePowers(limiter.forward(), limiter.strafe(), limiter.turn()), manual);
            }

            @Override
            public void stop(boolean brake) {
                limiter.reset();
                super.stop(brake);
            }
        };
    }
}