package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** No camera. Start on the rear side, where the hive cell faces up at match start. */
@Autonomous(name = "Auto - Blue Simple", group = "Auto", preselectTeleOp = "TeleOp - Two Drivers")
public class BlueSimpleAuto extends PreloadAuto {
    public BlueSimpleAuto() {
        super(false, false);
    }
}
