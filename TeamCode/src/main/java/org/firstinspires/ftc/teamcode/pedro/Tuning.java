package org.firstinspires.ftc.teamcode.pedro;

import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;
public class Tuning {
    // Tuners go here

    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner(hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    }

    @Tuner
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.5550099821012086);
                Controller secondaryTranslationalForward = Controller.proportional(0.2050613582465442);
                Controller primaryTranslationalLateral = Controller.proportional(1.3161966217775198);
                Controller secondaryTranslationalLateral = Controller.proportional(0.4862994823253352);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012241750660686447));
                c.brake.set(Controller.proportionalFeedforward(0.01040548806158348));

                c.headingFeedback.set(Controller.proportional(3.0209173048388784));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06977844841199682, 0.0062627141199618356));

                c.linearBrakeCoefficients.set(Matrix.diag(0.09807340842408212, 0.11547178467455751));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0025566292380803713, 0.0013644723614590433));

                c.maxAchievableForwardVelocity.set(72.22592250328573);
                c.maxAchievableStrafeVelocity.set(53.70671790199119);
                c.naturalForwardDeceleration.set(47.54943088870379);
                c.naturalStrafeDeceleration.set(78.86800785911338);
            }
    );

    @Tuner
    public static Procedure tests() {
        return new Tests(
                hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig),
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                null
        );
    }
}

