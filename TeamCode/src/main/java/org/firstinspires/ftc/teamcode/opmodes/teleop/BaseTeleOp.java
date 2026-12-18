package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.sequences.ShootSequence;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/**
 * Shared TeleOp setup and control scheme.
 * gamepad1 always drives; subclasses choose which gamepad runs the mechanisms.
 */
public abstract class BaseTeleOp extends LinearOpMode {
    protected Robot robot;
    protected ShootSequence shootSequence;

    /** The gamepad that controls intake, transfer and outtake. */
    protected abstract Gamepad operator();

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot = new Robot(hardwareMap);
        shootSequence = new ShootSequence(robot);

        waitForStart();
        while (opModeIsActive()) {
            handleDriver(gamepad1);
            handleOperator(operator());
            shootSequence.update();
            shootSequence.addTelemetry(telemetry);
            robot.update(telemetry);
        }
        robot.stop();
    }

    protected void handleDriver(Gamepad gp) {
        robot.drive.drive(gp.left_stick_y, -gp.left_stick_x, -gp.right_stick_x);
    }

    protected void handleOperator(Gamepad gp) {
        // Square: start spinning up the shooter (press again to cancel)
        // Triangle: once at speed, open blocker + feed for FEED_TIME_S, then everything stops
        if (gp.squareWasPressed()) {
            if (shootSequence.isActive()) shootSequence.cancel();
            else shootSequence.prepare();
        }
        if (gp.triangleWasPressed()) shootSequence.shoot();

        // While the sequence is feeding it owns the intake and transfer.
        if (shootSequence.isFeeding()) return;

        // Cross (held): intake + transfer + rear servo, same as "Test - One Gamepad"
        robot.intake.setState(gp.cross ? Intake.State.ON : Intake.State.OFF);
        robot.transfer.setState(gp.cross ? Transfer.State.FORWARD : Transfer.State.OFF);
        robot.transfer.setRearState(gp.cross ? Transfer.State.FORWARD : Transfer.State.OFF);
    }
}
