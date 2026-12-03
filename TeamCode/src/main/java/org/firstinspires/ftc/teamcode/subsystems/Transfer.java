package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.Constants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;

public class Transfer implements Subsystem {
    public enum State { OFF, FORWARD, REVERSE }

    private final DcMotor motor;
    private State state = State.OFF;

    public Transfer(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, HardwareNames.TRANSFER);
    }

    public void setState(State state) { this.state = state; }
    public State getState() { return state; }

    @Override
    public void update() {
        double power = Constants.Transfer.TRANSFER_POWER;
        switch (state) {
            case FORWARD: motor.setPower(power);  break;
            case REVERSE: motor.setPower(-power); break;
            default:      motor.setPower(0);      break;
        }
    }

    @Override
    public void stop() {
        state = State.OFF;
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Transfer", state);
    }
}
