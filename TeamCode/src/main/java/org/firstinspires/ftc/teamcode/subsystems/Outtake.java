package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.VelocityController;
import org.firstinspires.ftc.teamcode.config.Constants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;

import java.util.List;

/**
 * Two-roller outtake.
 * Outside the controller everything is in RPM (targets, telemetry, tolerance).
 * The controller only ever sees 0..1 values: RPM / MAX_MOTOR_RPM, converted in Roller.update().
 */
public class Outtake implements Subsystem {
    public enum State { OFF, ON }

    private final Roller front, back;
    private final Servo blocker;
    private final List<VoltageSensor> voltageSensors;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double batteryVoltage = Constants.Outtake.NOMINAL_VOLTAGE;

    private State state = State.OFF;
    private boolean blockerOpen = false;

    public Outtake(HardwareMap hardwareMap) {
        front = new Roller(hardwareMap.get(DcMotorEx.class, HardwareNames.OUTTAKE_FRONT));
        back = new Roller(hardwareMap.get(DcMotorEx.class, HardwareNames.OUTTAKE_BACK));
        blocker = hardwareMap.get(Servo.class, HardwareNames.BLOCKER);
        voltageSensors = hardwareMap.getAll(VoltageSensor.class);
        batteryVoltage = readBatteryVoltage();
    }

    public void setState(State state) { this.state = state; }
    public State getState() { return state; }

    public void toggle() {
        state = (state == State.ON) ? State.OFF : State.ON;
    }

    public void setBlockerOpen(boolean open) { blockerOpen = open; }
    public boolean isBlockerOpen() { return blockerOpen; }
    public void toggleBlocker() { blockerOpen = !blockerOpen; }

    public double getFrontTargetRPM() { return clampRPM(Constants.Outtake.FRONT_TARGET_RPM); }
    public double getBackTargetRPM() { return clampRPM(Constants.Outtake.BACK_TARGET_RPM); }

    public double getFrontMeasuredRPM() { return front.measuredRPM; }
    public double getBackMeasuredRPM() { return back.measuredRPM; }

    /** True only after both rollers have stayed inside tolerance for AT_SPEED_HOLD_S. */
    public boolean isAtSpeed() {
        return state == State.ON && front.isAtSpeed() && back.isAtSpeed();
    }

    @Override
    public void update() {
        if (voltageTimer.seconds() > 0.25) {
            batteryVoltage = readBatteryVoltage();
            voltageTimer.reset();
        }
        double voltageComp = Constants.Outtake.USE_VOLTAGE_COMP
                ? Constants.Outtake.NOMINAL_VOLTAGE / batteryVoltage
                : 1.0;

        front.pid.setGains(Constants.Outtake.FRONT_kP, Constants.Outtake.FRONT_kI,
                Constants.Outtake.FRONT_kS, Constants.Outtake.FRONT_kV);
        back.pid.setGains(Constants.Outtake.BACK_kP, Constants.Outtake.BACK_kI,
                Constants.Outtake.BACK_kS, Constants.Outtake.BACK_kV);
        front.pid.setIMax(Constants.Outtake.I_MAX);
        back.pid.setIMax(Constants.Outtake.I_MAX);
        front.pid.setIZone(rpmTo01(Constants.Outtake.I_ZONE_RPM));
        back.pid.setIZone(rpmTo01(Constants.Outtake.I_ZONE_RPM));

        boolean on = state == State.ON;
        front.update(on ? getFrontTargetRPM() : 0, voltageComp);
        back.update(on ? getBackTargetRPM() : 0, voltageComp);

        blocker.setPosition(blockerOpen ? Constants.Outtake.BLOCKER_OPEN : Constants.Outtake.BLOCKER_CLOSED);
    }

    private double readBatteryVoltage() {
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : voltageSensors) {
            double v = sensor.getVoltage();
            if (v > 0) lowest = Math.min(lowest, v);
        }
        return Double.isInfinite(lowest) ? Constants.Outtake.NOMINAL_VOLTAGE : lowest;
    }

    private static double clampRPM(double rpm) {
        return Math.max(0, Math.min(rpm, Constants.Outtake.MAX_MOTOR_RPM));
    }

    private static double ticksPerSecondToRPM(double tps) {
        return tps / Constants.Outtake.MOTOR_TICKS_PER_REV * 60.0;
    }

    /** The ONLY place where RPM becomes a 0..1 controller value. */
    private static double rpmTo01(double rpm) {
        return rpm / Constants.Outtake.MAX_MOTOR_RPM;
    }

    @Override
    public void stop() {
        state = State.OFF;
        blockerOpen = false;
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Outtake", isAtSpeed() ? "ON (at speed)" : state.toString());
        telemetry.addData(" Target RPM", "front %.0f back %.0f", front.targetRPM, back.targetRPM);
        telemetry.addData(" Measured RPM", "front %.0f back %.0f", front.measuredRPM, back.measuredRPM);
        telemetry.addData(" Motor Power", "front %.2f back %.2f", front.power, back.power);
        telemetry.addData(" Battery", "%.2f V", batteryVoltage);
        telemetry.addData(" Blocker", blockerOpen ? "OPEN" : "CLOSED");
    }

    public void addGraphData(Telemetry telemetry) {
        telemetry.addData("front target", front.targetRPM);
        telemetry.addData("front measured", front.measuredRPM);
        telemetry.addData("front power x1000", front.power * 1000);
        telemetry.addData("front ff", front.pid.getFFTerm());
        telemetry.addData("front p", front.pid.getPTerm());
        telemetry.addData("front i", front.pid.getITerm());
        telemetry.addData("back target", back.targetRPM);
        telemetry.addData("back measured", back.measuredRPM);
        telemetry.addData("back power x1000", back.power * 1000);
        telemetry.addData("back ff", back.pid.getFFTerm());
        telemetry.addData("back p", back.pid.getPTerm());
        telemetry.addData("back i", back.pid.getITerm());
        telemetry.addData("battery", batteryVoltage);
    }

    private static class Roller {
        final VelocityController pid = new VelocityController(0, 0, 0, 0);
        private final DcMotorEx motor;
        private final ElapsedTime inToleranceTimer = new ElapsedTime();
        private boolean inTolerance = false;
        double measuredRPM, targetRPM, power;

        Roller(DcMotorEx motor) {
            this.motor = motor;
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        void update(double targetRPM, double voltageComp) {
            this.targetRPM = targetRPM;
            measuredRPM = Math.abs(ticksPerSecondToRPM(motor.getVelocity()));
            power = pid.calculate(rpmTo01(targetRPM), rpmTo01(measuredRPM), voltageComp);
            motor.setPower(power);

            boolean nowInTolerance = targetRPM > 0
                    && Math.abs(targetRPM - measuredRPM) <= Constants.Outtake.AT_SPEED_TOLERANCE_RPM;
            if (nowInTolerance && !inTolerance) inToleranceTimer.reset();
            inTolerance = nowInTolerance;
        }

        boolean isAtSpeed() {
            return inTolerance && inToleranceTimer.seconds() >= Constants.Outtake.AT_SPEED_HOLD_S;
        }
    }
}
