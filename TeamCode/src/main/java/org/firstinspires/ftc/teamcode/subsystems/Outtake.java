package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.Constants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;

public class Outtake implements Subsystem {
    public enum State { OFF, ON }

    private final DcMotor front, back;
    private State state = State.OFF;

    public Outtake(HardwareMap hardwareMap) {
        front = hardwareMap.get(DcMotor.class, HardwareNames.OUTTAKE_FRONT);
        back  = hardwareMap.get(DcMotor.class, HardwareNames.OUTTAKE_BACK);
    }

    public void setState(State state) { this.state = state; }
    public State getState() { return state; }

    public void toggle() {
        state = (state == State.ON) ? State.OFF : State.ON;
    }

    @Override
    public void update() {
        boolean on = state == State.ON;
        front.setPower(on ? Constants.Outtake.FRONT_ROLLER_POWER : 0);
        back.setPower(on ? Constants.Outtake.BACK_ROLLER_POWER : 0);
    }

    @Override
    public void stop() {
        state = State.OFF;
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Outtake", state);
    }
}
