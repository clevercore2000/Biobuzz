package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static com.pedropathing.api.Paths.line;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.Constants;
import org.firstinspires.ftc.teamcode.pedro.ShootSpots;
import org.firstinspires.ftc.teamcode.sequences.ShootSequence;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/**
 * Shared TeleOp setup and control scheme. Full guide: docs/teleop-controls.md
 *
 * Driver (always gamepad1)              Operator (subclasses choose the gamepad)
 *   Sticks         drive, strafe, turn    Square    PREPARE: spin up + park / cancel
 *   Right trigger  intake (hold, either   Triangle  FIRE: lock the drive and feed
 *                  gamepad)
 *   Left bumper    slow drive (hold)      Circle    reverse intake + transfer (hold)
 *   Share          robot is on the        Cross     flower ramp open / closed
 *                  nearest shoot spot     Options   parking assist on / off
 * During INIT, gamepad1 D-pad left = blue, right = red.
 *
 * Place the robot at the start pose before INIT: it is the position reference, and that pose and its mirror
 * on the other side of the hive are the shoot spots. Only right after an auto does TeleOp continue from
 * where the robot is.
 *
 * The chassis is driven only through the Pedro Follower (not robot.drive), because the Follower writes
 * the drive motors on every update.
 */
public abstract class BaseTeleOp extends LinearOpMode {
    private static final double MATCH_S = 120;
    private static final double TRIGGER = 0.2;
    /** Stick deflection below which the sticks count as released. */
    private static final double STICK_RELEASED = 0.15;
    /** Stick deflection that takes control back from the Follower. High, so a light touch doesn't. */
    private static final double STICK_TAKEOVER = 0.5;

    protected Robot robot;
    protected Follower follower;
    protected ShootSequence shootSequence;

    private boolean red;
    private boolean assist;

    /** Where the Follower is parking or holding the robot; null while the driver has control. */
    private Pose target = null;
    /** The driver took control back (or the shot timed out): don't park again until Square or out of range. */
    private boolean declined = false;
    /** The driver usually still has the sticks pushed when parking starts, so wait for a release first. */
    private boolean sticksReleased = false;
    private boolean wasShooting = false;

    private final ElapsedTime matchTimer = new ElapsedTime();
    private boolean readyRumbled = false, nectarRumbled = false, parkRumbled = false;

    /** The gamepad that controls the shooter. */
    protected abstract Gamepad operator();

    /** Reference pose. autoPose is where an auto that ran just before ended, or null. */
    protected Pose startPose(Pose autoPose) {
        return autoPose != null ? autoPose : ShootSpots.audience(red);
    }

    /** Share button: the robot is standing on a known spot, so correct the position. */
    protected void fixPosition() {
        follower.setPose(ShootSpots.nearest(follower.pose(), red));
    }

    /** Override with false when the OpMode's coordinates aren't field coordinates. */
    protected boolean assistAvailable() { return true; }

    /** Extra work for subclasses, once per loop after the controls are read. */
    protected void onLoop() {}

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Read before create(), which starts recording the pose again.
        Pose autoPose = org.firstinspires.ftc.teamcode.pedro.Constants.lastPose;
        boolean started = false;
        try {
            init(autoPose);
            started = opModeIsActive();
            if (started) drive(autoPose);
        } finally {
            // Only an auto may hand over its pose: the robot is usually carried between TeleOp runs.
            org.firstinspires.ftc.teamcode.pedro.Constants.lastPose = started ? null : autoPose;
        }
    }

    private void init(Pose autoPose) {
        red = autoPose != null && autoPose.x() < ShootSpots.FIELD / 2;
        assist = assistAvailable();

        robot = new Robot(hardwareMap);
        // Built after Robot so Pedro's motor directions are the ones in effect.
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        follower.setPose(startPose(autoPose));
        shootSequence = new ShootSequence(robot);

        sleep(500); // let the Pinpoint settle, like the Pedro tests
        follower.setPose(startPose(autoPose));

        while (opModeInInit()) {
            boolean toBlue = gamepad1.dpadLeftWasPressed(), toRed = gamepad1.dpadRightWasPressed();
            if (toBlue || toRed) {
                red = toRed;
                if (autoPose == null) follower.setPose(startPose(null));
            }
            if (gamepad1.shareWasPressed()) fixPosition();
            follower.update();

            telemetry.addLine("D-pad left = BLUE, right = RED");
            telemetry.addLine(autoPose != null
                    ? "Continuing from auto. Wrong pose? Stand on a shoot spot and press Share."
                    : "Place the robot at the start pose, then press START.");
            addDriveTelemetry();
            telemetry.update();
        }
    }

    private void drive(Pose autoPose) {
        if (autoPose == null) follower.setPose(startPose(null));

        // Buttons pressed during INIT must not act at START.
        gamepad1.resetEdgeDetection();
        gamepad2.resetEdgeDetection();
        matchTimer.reset();

        while (opModeIsActive()) {
            handleOperator(operator());
            handleDriver(gamepad1);
            onLoop();
            shootSequence.update(inPosition());
            follower.update();
            rumbleCues();

            telemetry.addData("Time left", "%.0f s", Math.max(0, MATCH_S - matchTimer.seconds()));
            addDriveTelemetry();
            shootSequence.addTelemetry(telemetry);
            robot.updateMechanisms(telemetry);
            telemetry.update();
        }
        follower.stop();
        follower.update();
        robot.stop();
    }

    protected void handleOperator(Gamepad gp) {
        if (gp.squareWasPressed()) {
            if (shootSequence.isActive() && (!declined || shootSequence.isShooting())) {
                shootSequence.cancel();
            } else {
                shootSequence.prepare(); // no effect if already spinning: then this only parks again
                declined = false;
            }
        }
        // Fire only fires. Not prepared: light buzz, nothing else happens.
        if (gp.triangleWasPressed() && !shootSequence.shoot()) gp.rumble(0.3, 0.3, 400);
        if (gp.crossWasPressed()) robot.intake.toggleRamp();
        if (gp.optionsWasPressed()) assist = !assist && assistAvailable();

        // While the sequence is feeding it owns the intake and transfer.
        if (shootSequence.isFeeding()) return;

        boolean reverse = gp.circle;
        boolean collect = gamepad1.right_trigger > TRIGGER || gamepad2.right_trigger > TRIGGER;
        Transfer.State transfer = reverse ? Transfer.State.REVERSE
                : collect ? Transfer.State.FORWARD : Transfer.State.OFF;
        robot.intake.setState(reverse ? Intake.State.REVERSE : collect ? Intake.State.ON : Intake.State.OFF);
        robot.transfer.setState(transfer);
        robot.transfer.setRearState(transfer);
    }

    protected void handleDriver(Gamepad gp) {
        if (gp.shareWasPressed()) fixPosition();

        updateTarget(Math.max(Math.abs(gp.right_stick_x),
                Math.max(Math.abs(gp.left_stick_x), Math.abs(gp.left_stick_y))));

        if (target != null) {
            // When the path is done (or the Follower stopped), keep holding the target.
            if (!follower.following() && !follower.holding()) follower.hold(target);
        } else if (shootSequence.isShooting()) {
            follower.manual(0, 0, 0);
        } else {
            double scale = gp.left_bumper ? Constants.Drive.SLOW_SCALE : 1;
            follower.manual(-gp.left_stick_y * scale, -gp.left_stick_x * scale, -gp.right_stick_x * scale);
        }
    }

    /** Decide whether the Follower or the driver has the chassis. */
    private void updateTarget(double stick) {
        boolean shooting = shootSequence.isShooting();
        boolean timedOut = wasShooting && !shooting && shootSequence.isActive();
        wasShooting = shooting;

        if (!shootSequence.isActive() || !assist) {
            target = null;
            declined = false;
            return;
        }
        if (timedOut) {
            target = null;
            declined = true;
        }

        if (target == null) {
            Pose spot = ShootSpots.inRange(follower.pose(), red);
            if (spot == null) declined = false;

            if (spot != null && !declined) {
                goTo(spot);
                rumbleBoth(2);
                readyRumbled = false; // signal ready again once parked
            } else if (shooting) {
                goTo(follower.pose()); // not parking: hold and fire from here
            }
        } else if (!shooting) {
            if (stick < STICK_RELEASED) {
                sticksReleased = true;
            } else if (sticksReleased && stick > STICK_TAKEOVER) {
                target = null;
                declined = true;
            }
        }
    }

    private void goTo(Pose pose) {
        Pose current = follower.pose();
        target = pose;
        sticksReleased = false;
        if (current.distance(pose) < 1.0) {
            follower.hold(pose);
        } else {
            follower.follow(line(current, pose).linear(current.heading(), pose.heading()));
        }
    }

    /** On target and nearly stopped. Without a target (assist off) the sequence's settle time is enough. */
    private boolean inPosition() {
        if (target == null) return true;
        Pose p = follower.pose();
        return p.distance(target) <= Constants.ShootSpot.TOLERANCE_IN
                && Math.abs(Angle.normalizeSigned(p.heading() - target.heading()))
                        <= Math.toRadians(Constants.ShootSpot.TOLERANCE_DEG)
                && follower.velocity().linSpeed() <= Constants.ShootSpot.MAX_SPEED_IN_S;
    }

    private void rumbleCues() {
        if (!shootSequence.isActive()) {
            readyRumbled = false;
        } else if (!readyRumbled && shootSequence.getState() == ShootSequence.State.READY
                && inPosition()) {
            readyRumbled = true;
            rumbleBoth(1);
        }
        if (!nectarRumbled && matchTimer.seconds() >= MATCH_S - 60) {
            nectarRumbled = true;
            gamepad1.rumble(1000);
            gamepad2.rumble(1000);
        }
        if (!parkRumbled && matchTimer.seconds() >= MATCH_S - 20) {
            parkRumbled = true;
            rumbleBoth(3);
        }
    }

    private void rumbleBoth(int blips) {
        gamepad1.rumbleBlips(blips);
        gamepad2.rumbleBlips(blips);
    }

    private void addDriveTelemetry() {
        Pose p = follower.pose();
        telemetry.addData("Alliance", red ? "RED" : "BLUE");
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f°", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Drive", target != null ? "PARKING / HOLDING"
                : shootSequence.isShooting() ? "LOCKED" : "driver");
        if (assistAvailable()) {
            telemetry.addData("Parking", "%s  (%.0f in from spot)",
                    !assist ? "OFF, Options to enable"
                            : target != null ? "active"
                            : !shootSequence.isActive() ? "press Square"
                            : declined ? "paused, Square to park again"
                            : "too far",
                    p.distance(ShootSpots.nearest(p, red)));
        }
    }
}
