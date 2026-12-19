package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.Constants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;

public class Intake implements Subsystem {
    public enum State { OFF, ON, REVERSE }

    private final DcMotor motor;
    private State state = State.OFF;

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, HardwareNames.INTAKE);
    }

    public void setState(State state) { this.state = state; }
    public State getState() { return state; }

    @Override
    public void update() {
        double sign = state == State.ON ? 1 : state == State.REVERSE ? -1 : 0;
        motor.setPower(sign * Constants.Intake.INTAKE_POWER);
    }
    @Override
    public void stop() {
        state = State.OFF;
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Intake", state);
    }
}
