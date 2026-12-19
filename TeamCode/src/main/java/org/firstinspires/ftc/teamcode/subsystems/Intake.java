package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.Constants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;

public class Intake implements Subsystem {
    public enum State { OFF, ON, REVERSE }

    private final DcMotor motor;
    private final Servo ramp1, ramp2;
    private State state = State.OFF;
    private boolean rampOpen = false;

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, HardwareNames.INTAKE);
        ramp1 = hardwareMap.get(Servo.class, HardwareNames.RAMP_1);
        ramp2 = hardwareMap.get(Servo.class, HardwareNames.RAMP_2);
        ramp2.setDirection(Servo.Direction.REVERSE); // mounted mirrored
    }

    public void setState(State state) { this.state = state; }
    public State getState() { return state; }

    /** Ramp for intaking from the flowers. */
    public void toggleRamp() { rampOpen = !rampOpen; }

    @Override
    public void update() {
        double sign = state == State.ON ? 1 : state == State.REVERSE ? -1 : 0;
        motor.setPower(sign * Constants.Intake.INTAKE_POWER);

        double ramp = rampOpen ? Constants.Intake.RAMP_OPEN : Constants.Intake.RAMP_CLOSED;
        ramp1.setPosition(ramp);
        ramp2.setPosition(ramp + Constants.Intake.RAMP_2_TRIM);
    }
    @Override
    public void stop() {
        state = State.OFF;
        rampOpen = false;
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Intake", state);
        telemetry.addData("Ramp", rampOpen ? "OPEN" : "CLOSED");
    }
}
