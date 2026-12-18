package org.firstinspires.ftc.teamcode.opmodes.test;

import static com.pedropathing.api.Paths.line;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/**
 * Same as "Test - One Gamepad", plus a "go back to start" button driven by Pedro Pathing.
 *
 * Place the robot at the start pose (START_X / START_Y / START_HEADING_DEG, Pedro field
 * coordinates) before INIT.
 *
 * gamepad1 (PlayStation names, Xbox names in brackets)
 *   Left stick       drive / strafe
 *   Right stick      turn
 *   Cross    (A)     intake + transfer, while held
 *   Square   (X)     shooter on / off (toggle)
 *   Triangle (Y)     blocker open / closed (toggle)
 *   Right bumper     drive to the start pose if the robot is in the start pose's half of the
 *                    field, otherwise to its mirror image in the other half, then hold there
 *                    (same hold as Pedro's "Hold Test"). Move a stick to take control back.
 *
 * Halves: with SPLIT_AUDIENCE_REAR the field is split at y = 72 and poses mirror as
 * (x, 144 - y, -heading), e.g. BlueAud start (83.5, 8.8, 90) <-> BlueRear start (83.5, 135.3, -90).
 * Otherwise it is split at x = 72 and poses mirror as (144 - x, y, 180 - heading).
 *
 * The drivetrain is driven only through the Pedro Follower here (not Robot.drive),
 * because the Follower writes the drive motors on every update.
 */
@Config("ReturnToStart")
@TeleOp(name = "Test - One Gamepad + Return", group = "Test")
public class RobotTestOneGamepadReturn extends LinearOpMode {
    /** Where the robot is placed before INIT. Default: BlueAud start. */
    public static double START_X = 83.5;
    public static double START_Y = 8.8;
    public static double START_HEADING_DEG = 90;

    /** true: halves are audience / rear (split at y = 72). false: left / right (split at x = 72). */
    public static boolean SPLIT_AUDIENCE_REAR = true;

    /** Stick deflection that cancels the auto-drive and gives control back to the driver. */
    public static double CANCEL_DEADBAND = 0.15;

    private static final double FIELD = 144;
    private static final double MID = FIELD / 2;

    private Robot robot;
    private Follower follower;
    private Subsystem[] mechanisms;

    private boolean autoDriving = false;
    private Pose target = null;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot = new Robot(hardwareMap);
        // Built after Robot so Pedro's motor directions are the ones in effect.
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose());
        mechanisms = new Subsystem[]{robot.intake, robot.transfer, robot.outtake};

        Thread.sleep(500); // let the Pinpoint settle, like the Pedro tests
        follower.setPose(startPose());

        while (opModeInInit()) {
            follower.update();
            telemetry.addLine("Place the robot at the start pose, then press START.");
            addPoseTelemetry();
            telemetry.update();
        }

        follower.setPose(startPose());
        follower.update();

        while (opModeIsActive()) {
            handleChassis(gamepad1);
            handleSubsystems(gamepad1);
            follower.update();

            telemetry.addLine("Cross intake+transfer (hold) | Square shooter (toggle)");
            telemetry.addLine("Triangle blocker (toggle) | RB return to start (sticks cancel)");
            telemetry.addLine();
            addPoseTelemetry();
            addShooterTelemetry();
            updateMechanisms();
        }
        follower.stop();
        follower.update();
        robot.stop();
    }

    private void handleChassis(Gamepad gp) {
        boolean sticksMoved = Math.abs(gp.left_stick_x) > CANCEL_DEADBAND
                || Math.abs(gp.left_stick_y) > CANCEL_DEADBAND
                || Math.abs(gp.right_stick_x) > CANCEL_DEADBAND;

        if (gp.rightBumperWasPressed()) {
            startReturn();
        } else if (autoDriving && sticksMoved) {
            autoDriving = false;
            target = null;
        }

        if (autoDriving) {
            // When the path is done (or the Follower stopped), keep holding the target.
            if (!follower.following() && !follower.holding()) follower.hold(target);
        } else {
            // Robot-centric, same mapping as Pedro's Localization Test.
            follower.manual(-gp.left_stick_y, -gp.left_stick_x, -gp.right_stick_x);
        }
    }

    private void startReturn() {
        Pose current = follower.pose();
        Pose start = startPose();
        target = sameHalf(current, start) ? start : mirror(start);
        autoDriving = true;

        if (current.distance(target) < 1.0) {
            follower.hold(target);
        } else {
            follower.follow(line(current, target).linear(current.heading(), target.heading()));
        }
    }

    private void handleSubsystems(Gamepad gp) {
        robot.intake.setState(gp.cross ? Intake.State.ON : Intake.State.OFF);
        robot.transfer.setState(gp.cross ? Transfer.State.FORWARD : Transfer.State.OFF);
        robot.transfer.setRearState(gp.cross ? Transfer.State.FORWARD : Transfer.State.OFF);

        if (gp.squareWasPressed())   robot.outtake.toggle();
        if (gp.triangleWasPressed()) robot.outtake.toggleBlocker();
    }

    /** Like Robot.update(), but without the drive subsystem (the Follower owns the drive motors). */
    private void updateMechanisms() {
        for (Subsystem s : mechanisms) {
            s.update();
            s.addTelemetry(telemetry);
        }
        telemetry.update();
    }

    private static Pose startPose() {
        return new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
    }

    private static boolean sameHalf(Pose a, Pose b) {
        return SPLIT_AUDIENCE_REAR
                ? (a.y() < MID) == (b.y() < MID)
                : (a.x() < MID) == (b.x() < MID);
    }

    private static Pose mirror(Pose p) {
        return SPLIT_AUDIENCE_REAR
                ? new Pose(p.x(), FIELD - p.y(), -p.heading())
                : new Pose(FIELD - p.x(), p.y(), Math.PI - p.heading());
    }

    private void addPoseTelemetry() {
        Pose p = follower.pose();
        telemetry.addLine("=== POSE ===");
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
        Pose start = startPose();
        Pose next = sameHalf(p, start) ? start : mirror(start);
        telemetry.addData("RB goes to", "x %.1f  y %.1f  heading %.1f°  (%s)",
                next.x(), next.y(), Math.toDegrees(next.heading()),
                next == start ? "start" : "mirrored start");
        String mode = !autoDriving ? "manual"
                : follower.following() ? "driving to target"
                : "holding target";
        telemetry.addData("Drive mode", mode);
        if (autoDriving && target != null) {
            telemetry.addData("Target error", "%.1f in", p.distance(target));
        }
        telemetry.addLine();
    }

    private void addShooterTelemetry() {
        boolean on = robot.outtake.getState() == Outtake.State.ON;
        telemetry.addLine("=== SHOOTER ===");
        telemetry.addData("Outtake", !on ? "OFF  (Square to start)"
                : robot.outtake.isAtSpeed() ? "ON - AT SPEED" : "ON - spinning up");
        telemetry.addData("Front RPM", "target %.0f | measured %.0f",
                robot.outtake.getFrontTargetRPM(), robot.outtake.getFrontMeasuredRPM());
        telemetry.addData("Back RPM", "target %.0f | measured %.0f",
                robot.outtake.getBackTargetRPM(), robot.outtake.getBackMeasuredRPM());
        telemetry.addLine();
        robot.outtake.addGraphData(telemetry);
        telemetry.addLine();
    }
}
