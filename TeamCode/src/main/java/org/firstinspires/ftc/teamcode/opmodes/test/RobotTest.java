package org.firstinspires.ftc.teamcode.opmodes.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/**
 * Check every part of the robot, one at a time. Everything is on gamepad1.
 * Put the robot on a stand (wheels off the ground) for the WHEELS and DRIVE pages.
 *
 * RB / LB: next / previous page. Changing page stops everything.
 *
 * WHEELS     - spin one drive motor at a time
 *   X  front left     Y  front right
 *   A  back left      B  back right
 *   Hold LT to run backwards. All four should spin the same way (as if driving
 *   straight) and their encoders should all count in the same direction.
 *
 * DRIVE      - check the mecanum mixing
 *   Sticks     normal driving
 *   Dpad up    forward     Dpad down  backward
 *   Dpad left  strafe left Dpad right strafe right
 *   X / B      turn left / turn right
 *
 * MECHANISMS - each mechanism on its own
 *   A          toggle intake
 *   B          cycle transfer: off -> forward -> reverse
 *   X          toggle outtake
 *   Dpad up/down  outtake RPM +/- 250 (both rollers)
 *   Back       reset outtake RPM to Constants
 *   Dpad left  toggle outtake blocker (open / closed)
 *   Dpad right cycle transfer rear servo: off -> forward -> reverse
 *   Y          everything off
 */
@TeleOp(name = "Test - Whole Robot", group = "Test")
public class RobotTest extends LinearOpMode {
    private enum Page { WHEELS, DRIVE, MECHANISMS }

    private static final double WHEEL_TEST_POWER = 0.5;
    private static final double DRIVE_TEST_POWER = 0.5;
    private static final double RPM_STEP = 250;

    private Robot robot;
    private Page page = Page.WHEELS;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot = new Robot(hardwareMap);

        telemetry.addLine("Whole robot test ready. Put the robot on a stand.");
        telemetry.addLine("RB / LB to change page.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            Gamepad gp = gamepad1;

            Page[] pages = Page.values();
            if (gp.rightBumperWasPressed()) changePage(pages[(page.ordinal() + 1) % pages.length]);
            if (gp.leftBumperWasPressed())  changePage(pages[(page.ordinal() + pages.length - 1) % pages.length]);

            telemetry.addData("Page", "%s  (%d/%d, RB/LB to change)", page, page.ordinal() + 1, pages.length);
            switch (page) {
                case WHEELS:     wheelsPage(gp);     break;
                case DRIVE:      drivePage(gp);      break;
                case MECHANISMS: mechanismsPage(gp); break;
            }
            telemetry.addLine();

            robot.update(telemetry);
        }
        robot.stop();
    }

    private void changePage(Page newPage) {
        robot.stop();
        robot.outtake.useDefaultTargetRPM();
        page = newPage;
    }

    private void wheelsPage(Gamepad gp) {
        double power = gp.left_trigger > 0.2 ? -WHEEL_TEST_POWER : WHEEL_TEST_POWER;
        robot.drive.setWheelPowers(
                gp.x ? power : 0,
                gp.y ? power : 0,
                gp.a ? power : 0,
                gp.b ? power : 0);

        int[] pos = robot.drive.getWheelPositions();
        telemetry.addLine("Hold X=FL  Y=FR  A=BL  B=BR  (LT = backwards)");
        telemetry.addLine("All four wheels should spin the same way (robot-wise)");
        telemetry.addLine("and their encoders should all count the same way.");
        telemetry.addData("Encoders", "FL %d  FR %d  BL %d  BR %d", pos[0], pos[1], pos[2], pos[3]);
    }

    private void drivePage(Gamepad gp) {
        double forward = gp.left_stick_y;
        double strafe = -gp.left_stick_x;
        double turn = -gp.right_stick_x;

        // Sign conventions follow BaseTeleOp's stick mapping.
        if (gp.dpad_up)    forward = -DRIVE_TEST_POWER;
        if (gp.dpad_down)  forward = DRIVE_TEST_POWER;
        if (gp.dpad_left)  strafe = DRIVE_TEST_POWER;
        if (gp.dpad_right) strafe = -DRIVE_TEST_POWER;
        if (gp.x)          turn = DRIVE_TEST_POWER;
        if (gp.b)          turn = -DRIVE_TEST_POWER;

        robot.drive.drive(forward, strafe, turn);

        int[] pos = robot.drive.getWheelPositions();
        telemetry.addLine("Sticks drive. Dpad = forward/back/strafe, X/B = turn.");
        telemetry.addData("Encoders", "FL %d  FR %d  BL %d  BR %d", pos[0], pos[1], pos[2], pos[3]);
    }

    private void mechanismsPage(Gamepad gp) {
        if (gp.aWasPressed()) {
            robot.intake.setState(robot.intake.getState() == Intake.State.ON ? Intake.State.OFF : Intake.State.ON);
        }
        if (gp.bWasPressed()) {
            switch (robot.transfer.getState()) {
                case OFF:     robot.transfer.setState(Transfer.State.FORWARD); break;
                case FORWARD: robot.transfer.setState(Transfer.State.REVERSE); break;
                default:      robot.transfer.setState(Transfer.State.OFF);     break;
            }
        }
        if (gp.xWasPressed()) robot.outtake.toggle();
        if (gp.dpadLeftWasPressed()) robot.outtake.toggleBlocker();
        if (gp.dpadRightWasPressed()) {
            switch (robot.transfer.getRearState()) {
                case OFF:     robot.transfer.setRearState(Transfer.State.FORWARD); break;
                case FORWARD: robot.transfer.setRearState(Transfer.State.REVERSE); break;
                default:      robot.transfer.setRearState(Transfer.State.OFF);     break;
            }
        }

        if (gp.dpadUpWasPressed()) {
            robot.outtake.setTargetRPM(robot.outtake.getFrontTargetRPM() + RPM_STEP,
                    robot.outtake.getBackTargetRPM() + RPM_STEP);
        }
        if (gp.dpadDownWasPressed()) {
            robot.outtake.setTargetRPM(robot.outtake.getFrontTargetRPM() - RPM_STEP,
                    robot.outtake.getBackTargetRPM() - RPM_STEP);
        }
        if (gp.backWasPressed()) robot.outtake.useDefaultTargetRPM();

        if (gp.yWasPressed()) {
            robot.intake.setState(Intake.State.OFF);
            robot.transfer.setState(Transfer.State.OFF);
            robot.outtake.setState(Outtake.State.OFF);
            robot.outtake.setBlockerOpen(false);
            robot.transfer.setRearState(Transfer.State.OFF);
        }

        robot.drive.drive(0, 0, 0);

        telemetry.addLine("A intake | B transfer | X outtake | Y all off");
        telemetry.addLine("Dpad up/down outtake RPM | Back reset RPM");
        telemetry.addLine("Dpad left blocker | Dpad right rear servo");
    }
}
