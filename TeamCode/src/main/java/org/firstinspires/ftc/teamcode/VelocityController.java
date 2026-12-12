package org.firstinspires.ftc.teamcode;

/**
 * Velocity controller for flywheels / rollers.
 * output = (kS + kV * target) * voltageComp + kP * error + kI * integral
 * Works in whatever units you give it, as long as target and measured use the SAME units.
 * In Outtake both are 0..1 (RPM / MAX_MOTOR_RPM), so all gains are in 0..1 units.
 * Output is motor power, clamped to [0, 1].
 *
 * The I term only integrates when |error| < iZone, and is reset whenever the target changes,
 * so it can't wind up during spin-up and cause overshoot.
 */
public class VelocityController {
    private double kP, kI, kS, kV;
    private double iMax = 0.15;
    private double iZone = Double.MAX_VALUE;

    private double integral = 0;
    private long lastNanos = 0;
    private double lastTarget = Double.NaN;

    private double error, pTerm, iTerm, ffTerm, output;

    public VelocityController(double kP, double kI, double kS, double kV) {
        setGains(kP, kI, kS, kV);
    }

    /** Call every loop if you want gains to be live-tunable from Dashboard. */
    public void setGains(double kP, double kI, double kS, double kV) {
        this.kP = kP;
        this.kI = kI;
        this.kS = kS;
        this.kV = kV;
    }

    /** Max power the I term may contribute. */
    public void setIMax(double iMax) {
        this.iMax = Math.abs(iMax);
    }

    /** I only integrates when |error| is below this (same units as target). */
    public void setIZone(double iZone) {
        this.iZone = Math.abs(iZone);
    }

    public void reset() {
        integral = 0;
        lastNanos = 0;
        lastTarget = Double.NaN;
        error = pTerm = iTerm = ffTerm = output = 0;
    }

    public double calculate(double target, double measured) {
        return calculate(target, measured, 1.0);
    }

    /**
     * @param voltageComp nominalVoltage / batteryVoltage (1.0 to disable)
     */
    public double calculate(double target, double measured, double voltageComp) {
        if (target <= 0) {
            reset();
            return 0;
        }

        if (target != lastTarget) {
            integral = 0;
            lastTarget = target;
        }

        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0 : (now - lastNanos) / 1e9;
        lastNanos = now;

        error = target - measured;
        ffTerm = (kS + kV * target) * voltageComp;
        pTerm = kP * error;

        if (kI == 0 || Math.abs(error) > iZone) {
            integral = 0;
        } else if (dt > 0 && dt < 0.1) {
            double unclamped = ffTerm + pTerm + kI * integral;
            boolean pushingPastMax = unclamped >= 1.0 && error > 0;
            boolean pushingPastMin = unclamped <= 0.0 && error < 0;
            if (!pushingPastMax && !pushingPastMin) {
                integral += error * dt;
            }
            double limit = iMax / Math.abs(kI);
            integral = Math.max(-limit, Math.min(integral, limit));
        }
        iTerm = kI * integral;

        output = Math.max(0, Math.min(ffTerm + pTerm + iTerm, 1.0));
        return output;
    }

    public double getError() { return error; }
    public double getPTerm() { return pTerm; }
    public double getITerm() { return iTerm; }
    public double getFFTerm() { return ffTerm; }
    public double getOutput() { return output; }
}
