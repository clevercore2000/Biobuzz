package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.Constants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;

import java.util.List;

/**
 * Two-roller outtake, commanded in RPM.
 * Each roller uses a voltage-compensated feedforward (kS + kV * RPM) plus a proportional
 * feedback term on the encoder speed. If a roller's encoder looks unplugged, that roller
 * falls back to feedforward only.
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
        front = new Roller(hardwareMap.get(DcMotorEx.class, HardwareNames.OUTTAKE_FRONT));
        back  = new Roller(hardwareMap.get(DcMotorEx.class, HardwareNames.OUTTAKE_BACK));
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
        return frontTargetOverride != null ? frontTargetOverride : Constants.Outtake.FRONT_TARGET_RPM;
    }

    public double getBackTargetRPM() {
        return backTargetOverride != null ? backTargetOverride : Constants.Outtake.BACK_TARGET_RPM;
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
        front.update(on ? getFrontTargetRPM() : 0, batteryVoltage);
        back.update(on ? getBackTargetRPM() : 0, batteryVoltage);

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

    private static double ticksPerSecondToRPM(double ticksPerSecond) {
        return ticksPerSecond / Constants.Outtake.MOTOR_TICKS_PER_REV * 60.0;
    }

    @Override
    public void stop() {
        state = State.OFF;
        blockerOpen = false;
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Outtake", isAtSpeed() ?"ON (at speed)" : state.toString());
        telemetry.addData("  Target RPM", "front %.0f  back %.0f", getFrontTargetRPM(), getBackTargetRPM());
        telemetry.addData("  Measured RPM", "front %.0f  back %.0f", front.measuredRPM, back.measuredRPM);
        telemetry.addData("  Motor Power", "front %.2f  back %.2f", front.power, back.power);
        telemetry.addData("  Battery", "%.2f V", batteryVoltage);
        if (front.encoderFault || back.encoderFault) {
            telemetry.addData("  ENCODER FAULT", "%s%s- feedforward only",
                    front.encoderFault ? "front " : "", back.encoderFault ? "back " : "");
        }
        telemetry.addData("  Blocker", blockerOpen ? "OPEN" : "CLOSED");
    }

    /** One roller motor and its speed controller. */
    private static class Roller {
        private final DcMotorEx motor;
        private final ElapsedTime suspectTimer = new ElapsedTime();
        private boolean suspect = false;
        boolean encoderFault = false;
        double measuredRPM, power;

        Roller(DcMotorEx motor) {
            this.motor = motor;
            // Our own loop controls speed; don't let the hub run its velocity PID on top of it.
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        void update(double targetRPM, double batteryVoltage) {
            measuredRPM = ticksPerSecondToRPM(motor.getVelocity());

            if (targetRPM <= 0) {
                power = 0;
            } else {
                double rpm = clampRPM(targetRPM);
                double feedforward = (Constants.Outtake.kS + Constants.Outtake.kV * rpm)
                        * (Constants.Outtake.NOMINAL_VOLTAGE / batteryVoltage);
                double feedback = encoderFault ? 0 : Constants.Outtake.kP * (rpm - measuredRPM);
                power = Math.max(0, Math.min(feedforward + feedback, 1.0));
            }
            motor.setPower(power);
            checkEncoder();
        }

        /** Latch a fault if the motor is clearly being driven but the encoder reads (almost) nothing. */
        private void checkEncoder() {
            if (encoderFault) return;
            boolean looksDead = power >= Constants.Outtake.ENCODER_CHECK_POWER
                    && measuredRPM < Constants.Outtake.ENCODER_CHECK_RPM;
            if (!looksDead) {
                suspect = false;
            } else if (!suspect) {
                suspect = true;
                suspectTimer.reset();
            } else if (suspectTimer.seconds() >= Constants.Outtake.ENCODER_CHECK_SECONDS) {
                encoderFault = true;
            }
        }

        boolean isAtSpeed(double targetRPM) {
            return !encoderFault
                    && Math.abs(clampRPM(targetRPM) - measuredRPM) <= Constants.Outtake.AT_SPEED_TOLERANCE_RPM;
        }
    }
}
