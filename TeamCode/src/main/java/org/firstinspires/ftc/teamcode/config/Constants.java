package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/** Tunable values, editable live from FTC Dashboard. */
public final class Constants {
    private Constants() {}

    @Config("Intake")
    public static class Intake {
        public static double INTAKE_POWER = 1;
    }

    @Config("Transfer")
    public static class Transfer {
        public static double TRANSFER_POWER = 1;

        /** Power of the rear CR servo that pushes balls up. Its direction is set in Transfer. */
        public static double REAR_SERVO_POWER = 1;
    }

    @Config("Outtake")
    public static class Outtake {
        /**
         * Default roller speeds. Keep them below each roller's full-power speed (about 3000 front and
         * 1000 back with the belts), or the controller just sits at full power with no control.
         */
        public static double FRONT_TARGET_RPM = 2500;
        public static double BACK_TARGET_RPM = 850;

        /** Free speed of the outtake motors. Targets are clamped to this. */
        public static double MAX_MOTOR_RPM = 6000;

        /** Encoder ticks per output revolution: 28 for a bare goBILDA/REV motor. */
        public static double MOTOR_TICKS_PER_REV = 28;

        /*
         * Each roller has its own gains, because the belts load them very differently.
         *
         * Motor power = (kS + kV * targetRPM) * (NOMINAL_VOLTAGE / batteryVoltage)   feedforward
         *             + kP * error                                                   proportional
         *             + kI * (sum of error * seconds)                                integral
         * where error = targetRPM - measuredRPM.
         *
         * kS:  power needed just to get the roller turning (belt friction), at NOMINAL_VOLTAGE.
         * kV:  power per RPM at NOMINAL_VOLTAGE. Defaults are rough: full power gave about
         *      3000 RPM front and 1000 RPM back.
         * kP:  power per RPM of error. Makes the roller recover faster after a shot.
         * kI:  power per RPM*second of error. Removes the error that is left over, so the roller
         *      reaches its target even when kS / kV are off or the belt warms up.
         *
         * Tune with the belts warm (run ~30 s first), one roller at a time:
         *   1. kP = kI = 0. Adjust kV until the measured RPM settles near the target.
         *   2. Raise kI until the roller settles exactly on target within about a second.
         *      Too much kI = overshoot and slow swinging around the target.
         *   3. Raise kP until it recovers quickly after a shot without jitter.
         */
        public static double FRONT_kS = 0;
        public static double FRONT_kV = 1.0 / 3000;
        public static double FRONT_kP = 100;//0.0003;
        public static double FRONT_kI = 10;//0.0002;

        public static double BACK_kS = 0;
        public static double BACK_kV = 1.0 / 1000;
        public static double BACK_kP = 0.05; // 0.0005;
        public static double BACK_kI = 0;//0.0005;

        /** Battery voltage that kS and kV were tuned at. */
        public static double NOMINAL_VOLTAGE = 12.0;

        /** Rollers count as "at speed" when within this many RPM of the target. */
        public static double AT_SPEED_TOLERANCE_RPM = 100;

        /*
         * Encoder check: if a roller gets at least ENCODER_CHECK_POWER for ENCODER_CHECK_SECONDS but
         * reads below ENCODER_CHECK_RPM, its encoder is treated as unplugged and its feedback
         * (P and I) is turned off until the OpMode restarts. Without this, a missing encoder means
         * full power. The power is set high because the belts need a lot of power to start turning.
         */
        public static double ENCODER_CHECK_POWER = 0.6;
        public static double ENCODER_CHECK_RPM = 100;
        public static double ENCODER_CHECK_SECONDS = 1.0;

        /** Blocker servo positions (0..1). Tune live in Dashboard. */
        public static double BLOCKER_OPEN = 0.85;
        public static double BLOCKER_CLOSED = 0.95;
    }
}
