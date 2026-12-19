package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Auto - Blue Preload", group = "Auto", preselectTeleOp = "TeleOp - Two Drivers")
public class BluePreloadAuto extends PreloadAuto {
    public BluePreloadAuto() {
        super(false, true);
    }
}
