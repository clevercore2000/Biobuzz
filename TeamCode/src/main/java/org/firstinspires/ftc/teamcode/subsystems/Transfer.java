package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.Constants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;

/**
 * Transfer motor plus a continuous rotation servo at the rear that pushes balls up.
 * The motor and the rear servo are controlled independently.
 */
public class Transfer implements Subsystem {
    public enum State { OFF, FORWARD, REVERSE }

    private final DcMotor motor;
    private final CRServo rearServo;
    private State state = State.OFF;
    private State rearState = State.OFF;

    public Transfer(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, HardwareNames.TRANSFER);
        rearServo = hardwareMap.get(CRServo.class, HardwareNames.TRANSFER_REAR);
        rearServo.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void setState(State state) { this.state = state; }
    public State getState() { return state; }

    /** Rear servo: FORWARD pushes balls up. */
    public void setRearState(State rearState) { this.rearState = rearState; }
    public State getRearState() { return rearState; }

    @Override
    public void update() {
        motor.setPower(signFor(state) * Constants.Transfer.TRANSFER_POWER);
        rearServo.setPower(signFor(rearState) * Constants.Transfer.REAR_SERVO_POWER);
    }

    private static double signFor(State state) {
        switch (state) {
            case FORWARD: return 1;
            case REVERSE: return -1;
            default:      return 0;
        }
    }

    @Override
    public void stop() {
        state = State.OFF;
        rearState = State.OFF;
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Transfer", "motor %s  rear servo %s", state, rearState);
    }
}
