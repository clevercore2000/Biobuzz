package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.Constants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;

/**
 * Two-roller outtake, commanded in RPM.
 * Open-loop feedforward only: the target RPM is converted to a motor power.
 * Encoder speed is read for telemetry only; it does not affect the motor power.
 * A blocker servo stops balls from reaching the rollers until it is opened.
 */
public class Outtake implements Subsystem {
    public enum State { OFF, ON }

    private final DcMotorEx front, back;
    private final Servo blocker;
    private State state = State.OFF;
    private boolean blockerOpen = false;

    /** Custom targets set from code; null means "use Constants" (live-tunable in Dashboard). */
    private Double frontTargetOverride = null, backTargetOverride = null;
    private double frontPower, backPower;
    private double frontMeasuredRPM, backMeasuredRPM;

    public Outtake(HardwareMap hardwareMap) {
        front = hardwareMap.get(DcMotorEx.class, HardwareNames.OUTTAKE_FRONT);
        back  = hardwareMap.get(DcMotorEx.class, HardwareNames.OUTTAKE_BACK);
        blocker = hardwareMap.get(Servo.class, HardwareNames.BLOCKER);
    }

    public void setState(State state) { this.state = state; }
    public State getState() { return state; }

    public void toggle() {
        state = (state == State.ON) ? State.OFF : State.ON;
    }

    public void setBlockerOpen(boolean open) { blockerOpen = open; }
    public boolean isBlockerOpen() { return blockerOpen; }
    public void toggleBlocker() { blockerOpen = !blockerOpen; }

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

    /** Measured roller speed from the encoders (0 if no encoder cable is connected). */
    public double getFrontMeasuredRPM() { return frontMeasuredRPM; }
    public double getBackMeasuredRPM()  { return backMeasuredRPM; }

    @Override
    public void update() {
        frontMeasuredRPM = ticksPerSecondToRPM(front.getVelocity());
        backMeasuredRPM  = ticksPerSecondToRPM(back.getVelocity());

        if (state == State.OFF) {
            frontPower = 0;
            backPower = 0;
        } else {
            frontPower = rpmToPower(getFrontTargetRPM());
            backPower  = rpmToPower(getBackTargetRPM());
        }
        front.setPower(frontPower);
        back.setPower(backPower);

        blocker.setPosition(blockerOpen ? Constants.Outtake.BLOCKER_OPEN : Constants.Outtake.BLOCKER_CLOSED);
    }

    private static double clampRPM(double rpm) {
        return Math.max(0, Math.min(rpm, Constants.Outtake.MAX_MOTOR_RPM));
    }

    private static double ticksPerSecondToRPM(double ticksPerSecond) {
        return ticksPerSecond / Constants.Outtake.MOTOR_TICKS_PER_REV * 60.0;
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
        blockerOpen = false;
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Outtake", state);
        telemetry.addData("  Target RPM", "front %.0f  back %.0f", getFrontTargetRPM(), getBackTargetRPM());
        telemetry.addData("  Measured RPM", "front %.0f  back %.0f", frontMeasuredRPM, backMeasuredRPM);
        telemetry.addData("  Motor Power", "front %.2f  back %.2f", frontPower, backPower);
        telemetry.addData("  Blocker", blockerOpen ? "OPEN" : "CLOSED");
    }
}
