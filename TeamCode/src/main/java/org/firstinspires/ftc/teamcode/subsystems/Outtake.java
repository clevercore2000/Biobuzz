package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.Constants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;

import java.util.List;

/**
 * Two-roller outtake, commanded in RPM.
 * Each roller uses a voltage-compensated feedforward (kS + kV * RPM) plus proportional and
 * integral feedback on the encoder speed, with its own gains. If a roller's encoder looks
 * unplugged, that roller falls back to feedforward only.
 * A blocker servo stops balls from reaching the rollers until it is opened.
 */
public class Outtake implements Subsystem {
    public enum State { OFF, ON }

    private final Roller front, back;
    private final Servo blocker;
    private final List<VoltageSensor> voltageSensors;
    private State state = State.OFF;
    private boolean blockerOpen = false;
    private double batteryVoltage = Constants.Outtake.NOMINAL_VOLTAGE;

    /** Custom targets set from code; null means "use Constants" (live-tunable in Dashboard). */
    private Double frontTargetOverride = null, backTargetOverride = null;

    public Outtake(HardwareMap hardwareMap) {

        front = new Roller(hardwareMap.get(DcMotorEx.class, HardwareNames.OUTTAKE_FRONT), true);
        back  = new Roller(hardwareMap.get(DcMotorEx.class, HardwareNames.OUTTAKE_BACK), false);
        blocker = hardwareMap.get(Servo.class, HardwareNames.BLOCKER);
        voltageSensors = hardwareMap.getAll(VoltageSensor.class);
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
        return Constants.Outtake.FRONT_TARGET_RPM/4000;
    }

    public double getBackTargetRPM() {
        return Constants.Outtake.BACK_TARGET_RPM/4000;
    }

    /** Measured roller speed from the encoders (0 if no encoder cable is connected). */
    public double getFrontMeasuredRPM() { return front.measuredRPM; }
    public double getBackMeasuredRPM()  { return back.measuredRPM; }

    /**
     * True when the outtake is on and both rollers are within AT_SPEED_TOLERANCE_RPM of their
     * targets. Always false if either encoder is faulted, since the speed is then unknown.
     */
    public boolean isAtSpeed() {
        return state == State.ON
                && front.isAtSpeed(getFrontTargetRPM())
                && back.isAtSpeed(getBackTargetRPM());
    }

    @Override
    public void update() {
        batteryVoltage = readBatteryVoltage();

        boolean on = state == State.ON;
        front.update(on ? getFrontTargetRPM() : 0);
        back.update(on ? getBackTargetRPM() : 0);

        blocker.setPosition(blockerOpen ? Constants.Outtake.BLOCKER_OPEN : Constants.Outtake.BLOCKER_CLOSED);
    }

    /** Lowest reading among the hubs' voltage sensors; NOMINAL_VOLTAGE if none gives a reading. */
    private double readBatteryVoltage() {
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : voltageSensors) {
            double voltage = sensor.getVoltage();
            if (voltage > 0) lowest = Math.min(lowest, voltage);
        }
        return Double.isInfinite(lowest) ? Constants.Outtake.NOMINAL_VOLTAGE : lowest;
    }

    private static double clampRPM(double rpm) {
        return Math.max(0, Math.min(rpm, Constants.Outtake.MAX_MOTOR_RPM));
    }

    private static double TPSto01(double ticksPerSecond) {
        return (ticksPerSecond / Constants.Outtake.MOTOR_TICKS_PER_REV * 60.0)/6000;
    }

    @Override
    public void stop() {
        state = State.OFF;
        blockerOpen = false;
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Outtake", isAtSpeed() ?"ON (at speed)" : state.toString());
        telemetry.addData("  Target RPM", "front %.0f  back %.0f", front.targetRPMSc, back.targetRPMSc);
        telemetry.addData("  Measured RPM", "front %.0f  back %.0f", front.measuredRPM, back.measuredRPM);
        telemetry.addData("  Motor Power", "front %.2f  back %.2f", front.power, back.power);
        telemetry.addData("  Battery", "%.2f V", batteryVoltage);

        telemetry.addData("  Blocker", blockerOpen ? "OPEN" : "CLOSED");
    }
    public void addGraphData(Telemetry telemetry) {
        boolean on = state == State.ON;
        telemetry.addData("front target", on ? getFrontTargetRPM() : 0);
        telemetry.addData("front measured", front.measuredRPM);
        telemetry.addData("front power", front.power);
        telemetry.addData("back target", on ? getBackTargetRPM() : 0);
        telemetry.addData("back measured", back.measuredRPM);
        telemetry.addData("back power", back.power);
        telemetry.addData("battery", batteryVoltage);
        telemetry.addData("front targetRPMSc", front.targetRPMSc);
        telemetry.addData("back targetRPMSc", back.targetRPMSc);
        telemetry.addData("error", back.pid.getVelocityError());
    }

    @Config
    private static class Roller {
        private final PIDController pid;

        private final DcMotorEx motor;
        private final boolean isFront;
        double measuredRPM, power, targetRPMSc;

        Roller(DcMotorEx motor, boolean isFront) {
            pid = new PIDController(Constants.Outtake.BACK_kP, Constants.Outtake.BACK_kI, 0);
            this.motor = motor;
            this.isFront = isFront;
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        void update(double targetRPM) {

            measuredRPM = TPSto01(motor.getVelocity());
            targetRPMSc = targetRPM;
            //power = targetRPMSc+(targetRPM-measuredRPM)*Constants.Outtake.BACK_kP;//pid.getP();// + pid.calculate(measuredRPM,targetRPMSc);
            power = targetRPMSc + pid.calculate(measuredRPM,targetRPMSc);
            // power = 0.5 + ( 0.5 - 0 )*1
            motor.setPower(power);
        }
        boolean isAtSpeed(double targetRPM) {
            return Math.abs(clampRPM(targetRPM) - measuredRPM) <= Constants.Outtake.AT_SPEED_TOLERANCE_RPM;
        }
    }
}
