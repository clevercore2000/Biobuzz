package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.Constants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;

/**
 * Two-roller outtake, commanded in RPM.
 * Open-loop feedforward only: the target RPM is converted to a motor power, no encoder feedback.
 */
public class Outtake implements Subsystem {
    public enum State { OFF, ON }

    private final DcMotor front, back;
    private State state = State.OFF;

    /** Custom targets set from code; null means "use Constants" (live-tunable in Dashboard). */
    private Double frontTargetOverride = null, backTargetOverride = null;
    private double frontPower, backPower;

    public Outtake(HardwareMap hardwareMap) {
        front = hardwareMap.get(DcMotor.class, HardwareNames.OUTTAKE_FRONT);
        back  = hardwareMap.get(DcMotor.class, HardwareNames.OUTTAKE_BACK);
    }

    public void setState(State state) { this.state = state; }
    public State getState() { return state; }

    public void toggle() {
        state = (state == State.ON) ? State.OFF : State.ON;
    }

    /** Override the default target speeds (e.g. for different shooting distances). */
    public void setTargetRPM(double frontRPM, double backRPM) {
        frontTargetOverride = clampRPM(frontRPM);
        backTargetOverride = clampRPM(backRPM);
    }

    /** Go back to the target speeds from Constants (live-tunable in Dashboard). */
    public void useDefaultTargetRPM() {
        frontTargetOverride = null;
        backTargetOverride = null;
    }

    public double getFrontTargetRPM() {
        return frontTargetOverride != null ? frontTargetOverride : Constants.Outtake.FRONT_TARGET_RPM;
    }

    public double getBackTargetRPM() {
        return backTargetOverride != null ? backTargetOverride : Constants.Outtake.BACK_TARGET_RPM;
    }

    @Override
    public void update() {
        if (state == State.OFF) {
            frontPower = 0;
            backPower = 0;
        } else {
            frontPower = rpmToPower(getFrontTargetRPM());
            backPower  = rpmToPower(getBackTargetRPM());
        }
        front.setPower(frontPower);
        back.setPower(backPower);
    }

    private static double clampRPM(double rpm) {
        return Math.max(0, Math.min(rpm, Constants.Outtake.MAX_MOTOR_RPM));
    }

    private static double rpmToPower(double rpm) {
        double targetTPS = (clampRPM(rpm) / 60.0) * Constants.Outtake.MOTOR_TICKS_PER_REV;
        double power = targetTPS * Constants.Outtake.VELOCITY_FF;
        power = Math.max(0, Math.min(power, 1.0));
        if (power > 0 && power < Constants.Outtake.MIN_POWER) {
            power = Constants.Outtake.MIN_POWER;
        }
        return power;
    }

    @Override
    public void stop() {
        state = State.OFF;
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Outtake", state);
        telemetry.addData("  Target RPM", "front %.0f  back %.0f", getFrontTargetRPM(), getBackTargetRPM());
        telemetry.addData("  Motor Power", "front %.2f  back %.2f", frontPower, backPower);
    }
}
