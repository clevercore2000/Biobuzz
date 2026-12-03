package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

/** gamepad1 drives, gamepad2 runs the mechanisms. */
@TeleOp(name = "TeleOp - Two Drivers", group = "TeleOp")
public class TwoDriverTeleOp extends BaseTeleOp {
    @Override
    protected Gamepad operator() {
        return gamepad2;
    }
}
