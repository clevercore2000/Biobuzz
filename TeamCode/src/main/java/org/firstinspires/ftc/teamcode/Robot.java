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

    /** Everything except the drive. */
    private final List<Subsystem> mechanisms;

    public Robot(HardwareMap hardwareMap) {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drive = new MecanumDrive(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        outtake = new Outtake(hardwareMap);

        mechanisms = Arrays.asList(intake, transfer, outtake);
    }

    public void update(Telemetry telemetry) {
        drive.update();
        drive.addTelemetry(telemetry);
        updateMechanisms(telemetry);
        telemetry.update();
    }

    /** For OpModes where the Pedro Follower owns the drive motors. Doesn't send the telemetry. */
    public void updateMechanisms(Telemetry telemetry) {
        for (Subsystem subsystem : mechanisms) {
            subsystem.update();
            subsystem.addTelemetry(telemetry);
        }
    }

    public void stop() {
        drive.stop();
        drive.update();
        for (Subsystem subsystem : mechanisms) {
            subsystem.stop();
            subsystem.update();
        }
    }
}
