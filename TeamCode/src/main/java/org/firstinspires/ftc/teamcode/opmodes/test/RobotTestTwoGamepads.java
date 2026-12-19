package org.firstinspires.ftc.teamcode.opmodes.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/**
 * Whole robot test with two gamepads.
 *
 * gamepad1 - chassis
 *   Left stick   drive / strafe
 *   Right stick  turn
 *
 * gamepad2 - subsystems (PlayStation names, Xbox names in brackets)
 *   Cross    (A)  intake + transfer, while held
 *   Square   (X)  shooter on / off (toggle)
 *   Triangle (Y)  blocker open / closed (toggle)
 *   Circle   (B)  transfer rear servo, while held
 *
 * Telemetry shows shooter target vs. measured RPM. In FTC Dashboard, graph
 * "front target", "front measured", "back target" and "back measured"
 * (also "front power", "back power" and "battery").
 */
@Disabled
@TeleOp(name = "Test - Two Gamepads", group = "Test")
public class RobotTestTwoGamepads extends LinearOpMode {
    private Robot robot;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot = new Robot(hardwareMap);

        telemetry.addLine("Two gamepad test ready.");
        telemetry.addLine("GP1 drives | GP2: Cross intake+transfer, Square shooter, Triangle blocker, Circle rear servo");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            handleChassis(gamepad1);
            handleSubsystems(gamepad2);

            telemetry.addLine("GP2: Cross intake+transfer (hold) | Square shooter (toggle)");
            telemetry.addLine("     Triangle blocker (toggle) | Circle rear servo (hold)");
            telemetry.addLine();
            addShooterTelemetry();
            robot.update(telemetry);
        }
        robot.stop();
    }

    /** Same shooter readout as "Test - Shooter", plus plain numbers for the Dashboard graph. */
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

        // In FTC Dashboard, graph "front target" vs "front measured" and "back target" vs "back measured".
        robot.outtake.addGraphData(telemetry);
        telemetry.addLine();
    }

    private void handleChassis(Gamepad gp) {
        // Same stick mapping as BaseTeleOp.
        robot.drive.drive(gp.left_stick_y, -gp.left_stick_x, -gp.right_stick_x);
    }

    private void handleSubsystems(Gamepad gp) {
        robot.intake.setState(gp.cross ? Intake.State.ON : Intake.State.OFF);
        robot.transfer.setState(gp.cross ? Transfer.State.FORWARD : Transfer.State.OFF);
        robot.transfer.setRearState(gp.circle ? Transfer.State.FORWARD : Transfer.State.OFF);

        if (gp.squareWasPressed())   robot.outtake.toggle();
        if (gp.triangleWasPressed()) robot.outtake.toggleBlocker();
    }
}
