package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.Constants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.pedro.ShootSpots;
import org.firstinspires.ftc.teamcode.sequences.ShootSequence;

/**
 * Wait for the AprilTags of the hive cell in front of the robot (visible only while that cell faces up),
 * shoot the preloads, then park in the loading zone. No tag: keep the preloads and park.
 *
 * Starts on a TeleOp shoot spot. During INIT, gamepad1 D-pad up = rear side, down = audience side.
 * TeleOp continues from where this ends.
 */
public abstract class PreloadAuto extends LinearOpMode {
    /** An older camera result means the camera stopped answering. */
    private static final long MAX_STALENESS_MS = 250;

    private final boolean red;

    private Follower follower;
    private Limelight3A limelight;
    private boolean audience;
    private final ElapsedTime tagTimer = new ElapsedTime();

    protected PreloadAuto(boolean red) {
        this.red = red;
        audience = red; // at match start only the red audience and blue rear cells face up
    }

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap);
        // Built after Robot so Pedro's motor directions are the ones in effect.
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        ShootSequence shoot = new ShootSequence(robot);
        limelight = hardwareMap.get(Limelight3A.class, HardwareNames.LIMELIGHT);
        limelight.pipelineSwitch(0);
        limelight.start();

        follower.setPose(route()[0]);
        sleep(500); // let the Pinpoint settle, like the Pedro tests
        follower.setPose(route()[0]);

        while (opModeInInit()) {
            boolean up = gamepad1.dpadUpWasPressed(), down = gamepad1.dpadDownWasPressed();
            if (up || down) {
                audience = down;
                follower.setPose(route()[0]);
            }
            follower.update();
            telemetry.addLine("D-pad up = REAR side, down = AUDIENCE side");
            addStatus();
            telemetry.update();
        }

        if (opModeIsActive()) {
            Pose[] route = route();
            follower.setPose(route[0]);
            follower.hold(route[0]);
            tagTimer.reset();
            ElapsedTime timer = new ElapsedTime();
            boolean[] shooting = {false};

            Scheduler.reset();
            schedule(sequential(
                    waitUntil(() -> {
                        shooting[0] = tagTimer.seconds() >= Constants.Auto.TAG_STEADY_S;
                        return shooting[0] || timer.seconds() > Constants.Auto.LOOK_S;
                    }),
                    instant(() -> { if (shooting[0]) shoot.prepare(); }),
                    // Asked again every loop, so SHOOT_TIMEOUT_S can't drop the shot. False once it has been fed.
                    waitUntil(() -> !shoot.shoot() || timer.seconds() > Constants.Auto.PARK_AT_S),
                    instant(shoot::cancel),
                    follow(follower, line(route[0], route[1]).constant(route[0])),
                    follow(follower, line(route[1], route[2]).constant(route[0]))));

            while (opModeIsActive()) {
                if (!seesTag()) tagTimer.reset();
                Scheduler.execute();
                shoot.update(true);
                follower.update();

                telemetry.addData("Time", "%.1f s", timer.seconds());
                addStatus();
                shoot.addTelemetry(telemetry);
                robot.updateMechanisms(telemetry);
                telemetry.update();
            }
        }
        Scheduler.reset();
        limelight.stop();
        follower.stop();
        follower.update();
        robot.stop();
    }

    private Pose[] route() { return ShootSpots.parkRoute(red, audience); }

    /** A tag of our cell in front of the robot. The far cell has other IDs, so it doesn't count. */
    private boolean seesTag() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > MAX_STALENESS_MS) return false;
        int first = red ? (audience ? 34 : 30) : (audience ? 38 : 42); // manual 9.9, four IDs per cell
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (tag.getFiducialId() >= first && tag.getFiducialId() < first + 4) return true;
        }
        return false;
    }

    private void addStatus() {
        Pose p = follower.pose();
        telemetry.addData("Start", "%s, %s side", red ? "RED" : "BLUE", audience ? "AUDIENCE" : "REAR");
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Hive tag", seesTag() ? "visible" : "NOT visible");
    }
}
