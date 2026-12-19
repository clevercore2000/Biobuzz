package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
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
 * Shoot the preloads, then park in the loading zone. TeleOp continues from where this ends.
 *
 * With camera: starts on either shoot spot and waits for the AprilTags of the hive cell in front, which are visible
 * only while that cell faces up. Their IDs tell the side; if there are none, it is the side whose cell faces down at
 * match start (manual 10.3.1: blue audience, red rear), and it shoots anyway after LOOK_S.
 * Camera not working: shoots right away, but doesn't drive, because the side is unknown.
 *
 * Without camera: starts on the side whose cell faces up at match start (blue rear, red audience), shoots at once.
 */
public abstract class PreloadAuto extends LinearOpMode {
    /** No answer from the camera for this long means it isn't working. */
    private static final long CAMERA_TIMEOUT_MS = 1000;
    /** During INIT, forget the side when the tags have been gone this long (robot moved). */
    private static final double FORGET_S = 1;

    private final boolean red, useCamera;

    private Follower follower;
    private Limelight3A limelight;
    /** The side the robot is on, as far as known. */
    private boolean audience;
    /** Side of the upward cell in front of the robot, null while none is visible. */
    private Boolean visible = null;
    private final ElapsedTime visibleTimer = new ElapsedTime(), lastSeen = new ElapsedTime();

    protected PreloadAuto(boolean red, boolean useCamera) {
        this.red = red;
        this.useCamera = useCamera;
    }

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap);
        // Built after Robot so Pedro's motor directions are the ones in effect.
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        ShootSequence shoot = new ShootSequence(robot);
        if (useCamera) {
            limelight = hardwareMap.get(Limelight3A.class, HardwareNames.LIMELIGHT);
            limelight.pipelineSwitch(0);
            limelight.start();
        }

        sleep(500); // let the Pinpoint settle, like the Pedro tests
        setSide(useCamera != red);

        while (opModeInInit()) {
            if (useCamera) {
                look();
                if (audience == red && lastSeen.seconds() > FORGET_S) setSide(!red);
            }
            follower.update();
            addStatus();
            telemetry.update();
        }

        // From here only visible tags change the side, so the robot does what the Driver Station showed.
        ElapsedTime timer = new ElapsedTime();
        visibleTimer.reset();

        // The drive stays idle until the side is known.
        while (opModeIsActive() && useCamera && cameraWorks() && timer.seconds() < Constants.Auto.LOOK_S
                && !(visible != null && visibleTimer.seconds() >= Constants.Auto.TAG_STEADY_S)) {
            look();
            follower.update();
            addStatus();
            robot.updateMechanisms(telemetry);
            telemetry.update();
        }

        Scheduler.reset();
        if (opModeIsActive()) {
            Pose[] route = ShootSpots.parkRoute(red, audience);
            follower.setPose(route[0]);
            follower.hold(route[0]);
            shoot.prepare();
            Command shootAll = sequential(
                    // Asked again every loop, so SHOOT_TIMEOUT_S can't drop the shot. False once it has been fed.
                    waitUntil(() -> !shoot.shoot() || timer.seconds() > Constants.Auto.PARK_AT_S),
                    instant(shoot::cancel));
            // With the camera, audience == red only if the tags were seen.
            boolean sideKnown = !useCamera || audience == red || cameraWorks();
            schedule(!sideKnown ? shootAll : sequential(
                    shootAll,
                    follow(follower, line(route[0], route[1]).constant(route[0])),
                    follow(follower, line(route[1], route[2]).constant(route[0]))));
        }

        while (opModeIsActive()) {
            Scheduler.execute();
            shoot.update(true);
            follower.update();

            telemetry.addData("Time", "%.1f s", timer.seconds());
            addPose();
            shoot.addTelemetry(telemetry);
            robot.updateMechanisms(telemetry);
            telemetry.update();
        }
        Scheduler.reset();
        if (useCamera) limelight.stop();
        follower.stop();
        follower.update();
        robot.stop();
    }

    private void setSide(boolean audience) {
        this.audience = audience;
        follower.setPose(ShootSpots.parkRoute(red, audience)[0]);
    }

    private boolean cameraWorks() { return limelight.getTimeSinceLastUpdate() < CAMERA_TIMEOUT_MS; }

    /** Update which upward cell is visible and since when, and the side if there is one. */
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
        if (visible != null) {
            lastSeen.reset();
            if (visible != audience) setSide(visible);
        }
    }

    private void addStatus() {
        telemetry.addData("Camera", !useCamera ? "not used"
                : !cameraWorks() ? "NOT WORKING: shoots but doesn't park"
                : visible != null ? "sees the hive tags" : "no hive tags");
        addPose();
    }

    private void addPose() {
        Pose p = follower.pose();
        telemetry.addData("Start", "%s, %s", red ? "RED" : "BLUE",
                audience ? "AUDIENCE side" : "REAR side (far from the audience)");
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
