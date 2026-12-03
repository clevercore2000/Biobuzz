package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import java.util.Arrays;
import java.util.List;

/** The whole robot. Shared by every TeleOp and Autonomous OpMode. */
public class Robot {
    public final MecanumDrive drive;
    public final Intake intake;
    public final Transfer transfer;
    public final Outtake outtake;

    private final List<Subsystem> subsystems;

    public Robot(HardwareMap hardwareMap) {
        // Read all sensors/encoders on a hub in one transaction per loop.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drive = new MecanumDrive(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        outtake = new Outtake(hardwareMap);

        subsystems = Arrays.asList(drive, intake, transfer, outtake);
    }

    /** Apply every subsystem's state to the hardware and publish telemetry. Call once per loop. */
    public void update(Telemetry telemetry) {
        for (Subsystem subsystem : subsystems) {
            subsystem.update();
            subsystem.addTelemetry(telemetry);
        }
        telemetry.update();
    }

    /** Put every subsystem in its idle state and write it to the hardware. */
    public void stop() {
        for (Subsystem subsystem : subsystems) {
            subsystem.stop();
            subsystem.update();
        }
    }
}
