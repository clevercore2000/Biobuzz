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

import java.util.List;

/**
 * Wait for the AprilTags of the hive cell in front of the robot (visible only while that cell faces up),
 * shoot the preloads, then park in the loading zone. No tag: keep the preloads and park.
 *
 * Starts on either shoot spot of the alliance. The tags tell which one: their IDs if they are visible, and if
 * they never are, the side whose cell faces down at match start (manual 10.3.1: blue audience, red rear).
 * Camera not working: the side is unknown, so the robot stays where it is.
 * TeleOp continues from where this ends.
 */
public abstract class PreloadAuto extends LinearOpMode {
    private final boolean red;

    private Follower follower;
    private Limelight3A limelight;
    /** The side the robot is on, as far as known. */
    private boolean audience;
    /** Side of the upward cell in front of the robot, null while none is visible. */
    private Boolean visible = null;
    private final ElapsedTime visibleTimer = new ElapsedTime();

    protected PreloadAuto(boolean red) {
        this.red = red;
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

        sleep(500); // let the Pinpoint settle, like the Pedro tests
        setSide(!red);

        while (opModeInInit()) {
            look();
            setSide(visible != null ? visible : !red);
            follower.update();
            addStatus();
            telemetry.update();
        }

        // Start over: the robot may have been moved during INIT.
        visible = null;
        setSide(!red);
        ElapsedTime timer = new ElapsedTime();

        // The drive stays idle until the side is known.
        while (opModeIsActive() && timer.seconds() < Constants.Auto.LOOK_S
                && !(visible != null && visibleTimer.seconds() >= Constants.Auto.TAG_STEADY_S)) {
            look();
            follower.update();
            addStatus();
            robot.updateMechanisms(telemetry);
            telemetry.update();
        }

        Scheduler.reset();
        if (opModeIsActive() && (visible != null || limelight.isConnected())) {
            if (visible != null) {
                audience = visible;
                shoot.prepare();
            }
            Pose[] route = ShootSpots.parkRoute(red, audience);
            follower.setPose(route[0]);
            follower.hold(route[0]);
            schedule(sequential(
                    // Asked again every loop, so SHOOT_TIMEOUT_S can't drop the shot. False once it has been fed.
                    waitUntil(() -> !shoot.shoot() || timer.seconds() > Constants.Auto.PARK_AT_S),
                    instant(shoot::cancel),
                    follow(follower, line(route[0], route[1]).constant(route[0])),
                    follow(follower, line(route[1], route[2]).constant(route[0]))));
        }

        while (opModeIsActive()) {
            Scheduler.execute();
            shoot.update(true);
            follower.update();

            telemetry.addData("Time", "%.1f s", timer.seconds());
            addStatus();
            shoot.addTelemetry(telemetry);
            robot.updateMechanisms(telemetry);
            telemetry.update();
        }
        Scheduler.reset();
        limelight.stop();
        follower.stop();
        follower.update();
        robot.stop();
    }

    private void setSide(boolean audience) {
        this.audience = audience;
        follower.setPose(ShootSpots.parkRoute(red, audience)[0]);
    }

    /** Update which upward cell is visible, and since when. */
    private void look() {
        Boolean now = null;
        LLResult result = limelight.getLatestResult();
        if (limelight.isConnected() && result.isValid()) {
            List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
            int[] ids = new int[tags.size()];
            double[] x = new double[tags.size()];
            for (int i = 0; i < ids.length; i++) {
                ids[i] = tags.get(i).getFiducialId();
                x[i] = tags.get(i).getTargetXDegrees();
            }
            now = ShootSpots.upwardCell(red, ids, x);
        }
        if (now == null || !now.equals(visible)) visibleTimer.reset();
        visible = now;
    }

    private void addStatus() {
        Pose p = follower.pose();
        telemetry.addData("Camera", !limelight.isConnected() ? "NOT CONNECTED: will not move"
                : visible != null ? "sees the hive tags" : "no hive tags");
        telemetry.addData("Start", "%s, %s", red ? "RED" : "BLUE",
                audience ? "AUDIENCE side" : "REAR side (far from the audience)");
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
