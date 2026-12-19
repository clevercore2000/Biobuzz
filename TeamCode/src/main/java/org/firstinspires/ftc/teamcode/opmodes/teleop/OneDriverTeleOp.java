package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.Gamepad;

/** gamepad1 does everything. */
@Disabled
@TeleOp(name = "TeleOp - One Driver", group = "TeleOp")
public class OneDriverTeleOp extends BaseTeleOp {
    @Override
    protected Gamepad operator() {
        return gamepad1;
    }
}
