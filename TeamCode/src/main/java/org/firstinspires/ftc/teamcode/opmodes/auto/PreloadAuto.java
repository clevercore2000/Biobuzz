package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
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
import org.firstinspires.ftc.teamcode.subsystems.Intake;

import java.util.List;

/**
 * Shoot the preloads, then park in the loading zone. TeleOp continues from where this ends.
 *
 * With camera: starts on either shoot spot. The tags can't be read from the wall, so it drives forward (intake on),
 * looks for the AprilTags of the hive cell in front (visible only while that cell faces up) for LOOK_S, then drives
 * back (intake on) and shoots. Their IDs tell the side. If there are none, it is the side whose cell faces down at
 * match start (manual 10.3.1: blue audience, red rear): it waits NO_TAGS_WAIT_S and parks without shooting.
 * Camera not working: shoots right away, but doesn't park, because the side is unknown.
 *
 * Without camera: starts on the side whose cell faces up at match start (blue rear, red audience), shoots at once.
 */
public abstract class PreloadAuto extends LinearOpMode {
    /** No answer from the camera for this long means it isn't working. */
    private static final long CAMERA_TIMEOUT_MS = 1000;

    /** The tags may drop out of the picture this long and still count as visible. */
    private static final double DROPOUT_S = 0.3;
    /**
     * Time limit for the short drives to and from the look position. They only finish within 0.3 in of their end,
     * which the wall or friction can prevent; without a limit the robot would never shoot.
     */
    private static final double SHORT_DRIVE_MS = 2000;

    private final boolean red, useCamera;

    private Follower follower;
    private Limelight3A limelight;
    /** The side the robot is on. With the camera this is a guess until the tags have been looked for. */
    private boolean audience;
    private boolean looking = false, sideKnown = false;
    /** Side of the upward cell in front of the robot, null while none is visible. */
    private Boolean visible = null;
    private final ElapsedTime visibleTimer = new ElapsedTime(), lastSeen = new ElapsedTime();
    private String step = "", tagsRead = "none";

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
        audience = useCamera != red;
        follower.setPose(startPose());

        while (opModeInInit()) {
            if (useCamera) look();
            follower.update();
            addStatus();
            telemetry.update();
        }

        ElapsedTime timer = new ElapsedTime();
        Command shootAll = sequential(
                instant(() -> step = "shoot"),
                // Asked again every loop, so SHOOT_TIMEOUT_S can't drop the shot. False once it has been fed.
                waitUntil(() -> !shoot.shoot() || timer.seconds() > Constants.Auto.PARK_AT_S),
                instant(() -> {
                    shoot.cancel();
                    step = "shooting over";
                }));

        Scheduler.reset();
        follower.setPose(startPose());
        if (opModeIsActive() && useCamera && cameraWorks()) {
            looking = true;
            ElapsedTime lookTimer = new ElapsedTime();
            schedule(sequential(
                    instant(() -> {
                        step = "drive to look position";
                        robot.intake.setState(Intake.State.ON);
                    }),
                    race(follow(follower, line(startPose(), lookPose()).constant(startPose())), waitMs(SHORT_DRIVE_MS)),
                    instant(() -> {
                        step = "look for tags";
                        robot.intake.setState(Intake.State.OFF);
                        lookTimer.reset();
                    }),
                    waitUntil(() -> lookTimer.seconds() > Constants.Auto.LOOK_S || !cameraWorks()
                            || (visible != null && visibleTimer.seconds() >= Constants.Auto.TAG_STEADY_S)),
                    lazy(() -> visible == null && cameraWorks()
                            // No tags: the cell in front faces down, so the guessed side is right. Don't shoot.
                            ? sequential(
                                    instant(() -> {
                                        decideSide();
                                        step = "no tags: waiting";
                                    }),
                                    waitMs((long) (Constants.Auto.NO_TAGS_WAIT_S * 1000)),
                                    lazy(this::park))
                            : sequential(
                                    instant(() -> {
                                        decideSide();
                                        shoot.prepare();
                                        robot.intake.setState(Intake.State.ON);
                                        step = "drive back";
                                    }),
                                    waitMs(200), // drive off until the Pinpoint reports the new pose
                                    // lazy: after decideSide(), which may have moved the pose to the other side
                                    lazy(() -> race(follow(follower, line(lookPose(), startPose()).constant(startPose())), waitMs(SHORT_DRIVE_MS))),
                                    instant(() -> {
                                        robot.intake.setState(Intake.State.OFF);
                                        follower.hold(startPose());
                                    }),
                                    waitMs(500), // stand still before shooting
                                    shootAll,
                                    lazy(() -> sideKnown ? park() : null)))));
        } else if (opModeIsActive()) {
            follower.hold(startPose());
            shoot.prepare();
            schedule(useCamera ? shootAll : sequential(shootAll, park()));
        }

        while (opModeIsActive()) {
            if (looking) look();
            Scheduler.execute();
            shoot.update(true);
            follower.update();

            telemetry.addData("Step", "%s  (%.1f s)", step, timer.seconds());
            addStatus();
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

    private Pose startPose() { return ShootSpots.parkRoute(red, audience)[0]; }

    /** Where the camera reads the tags: straight ahead of the start. */
    private Pose lookPose() {
        // At most 30 in, so the robot stays clear of the hive.
        double forward = Math.max(1, Math.min(Constants.Auto.LOOK_FORWARD_IN, 30));
        Pose start = startPose();
        return new Pose(start.x(), start.y() + (audience ? forward : -forward), start.heading());
    }

    private Command park() {
        Pose[] route = ShootSpots.parkRoute(red, audience);
        return sequential(
                instant(() -> step = "park"),
                follow(follower, line(follower.pose(), route[1]).constant(route[0])), // also from the look position
                follow(follower, line(route[1], route[2]).constant(route[0])));
    }

    /** Looking is over: if the tags show that the robot is on the other side, correct its position. */
    private void decideSide() {
        looking = false;
        sideKnown = visible != null || cameraWorks();
        follower.stop(); // the target was in the old coordinates
        if (visible != null && visible != audience) {
            audience = visible;
            follower.setPose(ShootSpots.otherSide(follower.pose(), red));
        }
    }

    private boolean cameraWorks() { return limelight.getTimeSinceLastUpdate() < CAMERA_TIMEOUT_MS; }

    /** Update which upward cell is visible and since when. */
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
            if (ids.length > 0) {
                StringBuilder text = new StringBuilder();
                for (int i = 0; i < ids.length; i++) text.append(String.format("%d (x %.0f)  ", ids[i], x[i]));
                tagsRead = text.toString();
            }
        }
        if (now != null) lastSeen.reset();
        else if (lastSeen.seconds() < DROPOUT_S) return;
        if (now == null || !now.equals(visible)) visibleTimer.reset();
        visible = now;
    }

    private void addStatus() {
        Pose p = follower.pose();
        telemetry.addData("Camera", !useCamera ? "not used"
                : !cameraWorks() ? "NOT WORKING: shoots but doesn't park"
                : visible != null ? "sees the hive tags" : "works, no hive tags");
        if (useCamera) telemetry.addData("Last tags", tagsRead); // x: negative = left in the picture
        telemetry.addData("Side", "%s, %s%s", red ? "RED" : "BLUE",
                audience ? "AUDIENCE side" : "REAR side (far from the audience)",
                useCamera && !sideKnown ? " ? (decided after looking)" : "");
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
