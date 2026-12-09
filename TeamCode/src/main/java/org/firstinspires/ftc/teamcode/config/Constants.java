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
        /** Default roller speeds. */
        public static double FRONT_TARGET_RPM = 4800;
        public static double BACK_TARGET_RPM = 6000;

        /** Free speed of the outtake motors. Targets are clamped to this. */
        public static double MAX_MOTOR_RPM = 6000;

        /** Encoder ticks per output revolution: 28 for a bare goBILDA/REV motor. */
        public static double MOTOR_TICKS_PER_REV = 28;

        /*
         * Motor power = (kS + kV * targetRPM) * (NOMINAL_VOLTAGE / batteryVoltage)   feedforward
         *             + kP * (targetRPM - measuredRPM)                               feedback
         *
         * Tune kS / kV with feedback off (kP = 0): run a few powers with the rollers attached, note
         * the measured RPM at each, and fit power = kS + kV * RPM (scale the powers to 12 V first).
         * Then raise kP until the rollers recover quickly after a shot without oscillating.
         */

        /** Power needed just to get the rollers turning (static friction), at NOMINAL_VOLTAGE. */
        public static double kS = 0;

        /** Power per RPM at NOMINAL_VOLTAGE. 1 / 6000 assumes the bare motor's free speed. */
        public static double kV = 1.0 / 6000;

        /** Power per RPM of speed error. 0 turns feedback off (feedforward only). */
        public static double kP = 0.0003;

        /** Battery voltage that kS and kV were tuned at. */
        public static double NOMINAL_VOLTAGE = 12.0;

        /** Rollers count as "at speed" when within this many RPM of the target. */
        public static double AT_SPEED_TOLERANCE_RPM = 100;

        /*
         * Encoder check: if a roller gets at least ENCODER_CHECK_POWER for ENCODER_CHECK_SECONDS but
         * reads below ENCODER_CHECK_RPM, its encoder is treated as unplugged and its feedback is
         * turned off until the OpMode restarts. Without this, a missing encoder means full power.
         */
        public static double ENCODER_CHECK_POWER = 0.3;
        public static double ENCODER_CHECK_RPM = 100;
        public static double ENCODER_CHECK_SECONDS = 0.5;

        /** Blocker servo positions (0..1). Tune live in Dashboard. */
        public static double BLOCKER_OPEN = 0.85;
        public static double BLOCKER_CLOSED = 0.95;
    }
}
