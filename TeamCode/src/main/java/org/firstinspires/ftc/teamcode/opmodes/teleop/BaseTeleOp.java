package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/**
 * Shared TeleOp setup and control scheme.
 * gamepad1 always drives; subclasses choose which gamepad runs the mechanisms.
 */
public abstract class BaseTeleOp extends LinearOpMode {
    protected Robot robot;

    /** The gamepad that controls intake, transfer and outtake. */
    protected abstract Gamepad operator();

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot = new Robot(hardwareMap);

        waitForStart();
        while (opModeIsActive()) {
            handleDriver(gamepad1);
            handleOperator(operator());
            robot.update(telemetry);
        }
        robot.stop();
    }

    protected void handleDriver(Gamepad gp) {
        robot.drive.drive(gp.left_stick_y, -gp.left_stick_x, -gp.right_stick_x);
    }

    protected void handleOperator(Gamepad gp) {
        // A: intake + transfer (feed), Y: intake only, B: reverse transfer
        robot.intake.setState(gp.a || gp.y ? Intake.State.ON : Intake.State.OFF);

        if (gp.b)      robot.transfer.setState(Transfer.State.REVERSE);
        else if (gp.a) robot.transfer.setState(Transfer.State.FORWARD);
        else           robot.transfer.setState(Transfer.State.OFF);

        // X: toggle outtake
        if (gp.xWasPressed()) robot.outtake.toggle();
    }
}
