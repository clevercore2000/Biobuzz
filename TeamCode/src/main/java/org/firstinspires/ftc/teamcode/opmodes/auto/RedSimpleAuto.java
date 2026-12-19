package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** No camera. Start on the audience side, where the hive cell faces up at match start. */
@Autonomous(name = "Auto - Red Simple", group = "Auto", preselectTeleOp = "TeleOp - Two Drivers")
public class RedSimpleAuto extends PreloadAuto {
    public RedSimpleAuto() {
        super(true, false);
    }
}
