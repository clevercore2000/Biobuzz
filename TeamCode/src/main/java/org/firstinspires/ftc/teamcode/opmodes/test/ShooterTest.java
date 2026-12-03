package org.firstinspires.ftc.teamcode.opmodes.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/**
 * Find good outtake RPMs on the field. Everything is on gamepad1.
 *
 *   X              toggle outtake
 *   Dpad up/down   front roller RPM +/- step
 *   Dpad right/left back roller RPM +/- step
 *   Bumpers        both rollers +/- step (RB up, LB down)
 *   B              cycle step size (50 / 100 / 250 / 500)
 *   Right trigger  feed: intake + transfer forward (shoot)
 *   Left trigger   reverse transfer (clear a jam)
 *   Back           reset RPMs to the Constants defaults
 *   Sticks         drive, to reposition between shots
 *
 * Telemetry shows target vs. measured (encoder) RPM. In FTC Dashboard, graph
 * "front target", "front measured", "back target" and "back measured".
 *
 * When you find good values, copy them into config/Constants.java.
 */
@TeleOp(name = "Test - Shooter", group = "Test")
public class ShooterTest extends LinearOpMode {
    private static final double[] STEPS = {50, 100, 250, 500};

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Robot robot = new Robot(hardwareMap);

        double frontRPM = Constants.Outtake.FRONT_TARGET_RPM;
        double backRPM = Constants.Outtake.BACK_TARGET_RPM;
        int stepIndex = 1;

        telemetry.addLine("Shooter test ready. X = outtake, dpad = RPM, RT = shoot.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double step = STEPS[stepIndex];

            // --- Adjust targets ---
            if (gamepad1.dpadUpWasPressed())    frontRPM += step;
            if (gamepad1.dpadDownWasPressed())  frontRPM -= step;
            if (gamepad1.dpadRightWasPressed()) backRPM += step;
            if (gamepad1.dpadLeftWasPressed())  backRPM -= step;
            if (gamepad1.rightBumperWasPressed()) { frontRPM += step; backRPM += step; }
            if (gamepad1.leftBumperWasPressed())  { frontRPM -= step; backRPM -= step; }
            if (gamepad1.bWasPressed()) stepIndex = (stepIndex + 1) % STEPS.length;
            if (gamepad1.backWasPressed()) {
                frontRPM = Constants.Outtake.FRONT_TARGET_RPM;
                backRPM = Constants.Outtake.BACK_TARGET_RPM;
            }

            double max = Constants.Outtake.MAX_MOTOR_RPM;
            frontRPM = Math.max(0, Math.min(frontRPM, max));
            backRPM = Math.max(0, Math.min(backRPM, max));
            robot.outtake.setTargetRPM(frontRPM, backRPM);

            if (gamepad1.xWasPressed()) robot.outtake.toggle();

            // --- Feed ---
            boolean feeding = gamepad1.right_trigger > 0.2;
            boolean reversing = gamepad1.left_trigger > 0.2;
            robot.intake.setState(feeding ? Intake.State.ON : Intake.State.OFF);
            if (reversing)     robot.transfer.setState(Transfer.State.REVERSE);
            else if (feeding)  robot.transfer.setState(Transfer.State.FORWARD);
            else               robot.transfer.setState(Transfer.State.OFF);

            // --- Drive ---
            robot.drive.drive(gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);

            // --- Telemetry ---
            telemetry.addLine("=== SHOOTER TEST ===");
            telemetry.addData("Step", "%.0f RPM  (B to change)", step);
            telemetry.addData("Outtake", robot.outtake.getState() == Outtake.State.ON ? "ON" : "OFF  (X to start)");
            telemetry.addData("Front RPM", "target %.0f | measured %.0f  (dpad up/down)",
                    frontRPM, robot.outtake.getFrontMeasuredRPM());
            telemetry.addData("Back RPM", "target %.0f | measured %.0f  (dpad right/left)",
                    backRPM, robot.outtake.getBackMeasuredRPM());
            telemetry.addData("Feeding", feeding ? "YES" : "no  (right trigger)");
            telemetry.addLine();

            // Plain numbers so FTC Dashboard can graph them.
            boolean on = robot.outtake.getState() == Outtake.State.ON;
            telemetry.addData("front target", on ? frontRPM : 0);
            telemetry.addData("front measured", robot.outtake.getFrontMeasuredRPM());
            telemetry.addData("back target", on ? backRPM : 0);
            telemetry.addData("back measured", robot.outtake.getBackMeasuredRPM());

            robot.update(telemetry);
        }
        robot.stop();
    }
}
