package org.firstinspires.ftc.teamcode.opmodes.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.Constants;
import org.firstinspires.ftc.teamcode.opmodes.teleop.BaseTeleOp;

import java.util.ArrayList;
import java.util.List;

/**
 * Drive around and read where the robot is, in Pedro coordinates (inches, degrees),
 * measured from the start pose below (default 0, 0, 0 = "where the robot stood at INIT").
 * Also shows distance and aim error to a target point, and lets you change outtake RPM
 * and record (distance, RPM) samples to build a distance -> RPM table.
 *
 * gamepad1 drives and runs the mechanisms (same buttons as the normal TeleOp), plus:
 *   dpad up/down     front roller target RPM +/- RPM_STEP
 *   dpad right/left  back roller target RPM +/- RPM_STEP
 *   right bumper     toggle blocker
 *   left bumper      record a sample (pose, distance to target, RPMs)
 *   back / share     reset pose to the start pose
 */
@Config("PoseFinder")
@TeleOp(name = "Test - Pose Finder", group = "Test")
public class PoseFinder extends BaseTeleOp {
    /** Pose the robot is placed at before INIT. Leave at 0 to measure from wherever it starts. */
    public static double START_X = 0;
    public static double START_Y = 0;
    public static double START_HEADING_DEG = 0;

    /** Point to measure distance and aim to (e.g. the goal). In the same coordinates as the start pose. */
    public static double TARGET_X = 0;
    public static double TARGET_Y = 0;

    public static double RPM_STEP = 50;

    private PinpointLocalizer localizer;
    private final List<String> samples = new ArrayList<>();

    @Override
    protected Gamepad operator() {
        return gamepad1;
    }

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot = new Robot(hardwareMap);
        localizer = new PinpointLocalizer(hardwareMap, org.firstinspires.ftc.teamcode.pedro.Constants.localizerConfig);
        localizer.setPose(startPose());

        while (opModeInInit()) {
            localizer.update();
            addPoseTelemetry(gamepad1);
            telemetry.update();
        }

        while (opModeIsActive()) {
            localizer.update();
            handleDriver(gamepad1);
            handleOperator(gamepad1);
            handleTuning(gamepad1);
            addPoseTelemetry(gamepad1);
            robot.update(telemetry);
        }
        robot.stop();
    }

    private static Pose startPose() {
        return new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
    }

    private void handleTuning(Gamepad gp) {
        if (gp.dpadUpWasPressed())    Constants.Outtake.FRONT_TARGET_RPM += RPM_STEP;
        if (gp.dpadDownWasPressed())  Constants.Outtake.FRONT_TARGET_RPM = Math.max(0, Constants.Outtake.FRONT_TARGET_RPM - RPM_STEP);
        if (gp.dpadRightWasPressed()) Constants.Outtake.BACK_TARGET_RPM += RPM_STEP;
        if (gp.dpadLeftWasPressed())  Constants.Outtake.BACK_TARGET_RPM = Math.max(0, Constants.Outtake.BACK_TARGET_RPM - RPM_STEP);

        if (gp.rightBumperWasPressed()) robot.outtake.toggleBlocker();
        if (gp.backWasPressed()) localizer.setPose(startPose());

        if (gp.leftBumperWasPressed()) {
            Pose p = localizer.pose();
            String sample = String.format("#%d  dist %.1f in  front %.0f  back %.0f  (x %.1f y %.1f h %.0f)",
                    samples.size() + 1, distanceToTarget(p),
                    robot.outtake.getFrontTargetRPM(), robot.outtake.getBackTargetRPM(),
                    p.x(), p.y(), Math.toDegrees(p.heading()));
            samples.add(sample);
            RobotLog.ii("PoseFinder", sample);
        }
    }

    private static double distanceToTarget(Pose p) {
        return Math.hypot(TARGET_X - p.x(), TARGET_Y - p.y());
    }

    private void addPoseTelemetry(Gamepad gp) {
        Pose p = localizer.pose();
        Pose start = startPose();

        double angleToTarget = Math.atan2(TARGET_Y - p.y(), TARGET_X - p.x());
        double aimError = Math.toDegrees(normalize(angleToTarget - p.heading()));

        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("From start", "dx %.1f  dy %.1f  dist %.1f in",
                p.x() - start.x(), p.y() - start.y(), p.distance(start));
        telemetry.addData("To target", "dist %.1f in  aim error %.1f°  (target %.1f, %.1f)",
                distanceToTarget(p), aimError, TARGET_X, TARGET_Y);
        telemetry.addLine("LB record sample · RB blocker · dpad RPM · back reset pose");
        for (String s : samples) telemetry.addLine(s);
    }

    /** Wrap an angle to (-pi, pi]. */
    private static double normalize(double radians) {
        while (radians > Math.PI)   radians -= 2 * Math.PI;
        while (radians <= -Math.PI) radians += 2 * Math.PI;
        return radians;
    }
}
