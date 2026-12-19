package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Auto - Red Preload", group = "Auto", preselectTeleOp = "TeleOp - Two Drivers")
public class RedPreloadAuto extends PreloadAuto {
    public RedPreloadAuto() {
        super(true, true);
    }
}
