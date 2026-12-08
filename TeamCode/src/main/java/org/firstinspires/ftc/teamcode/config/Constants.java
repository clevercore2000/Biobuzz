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
        /** Default roller speeds. 4800 / 6000 give the old 0.8 / 1.0 powers with the values below. */
        public static double FRONT_TARGET_RPM = 4800;
        public static double BACK_TARGET_RPM = 6000;

        /** Free speed of the outtake motors. Targets are clamped to this. */
        public static double MAX_MOTOR_RPM = 6000;

        /** Encoder ticks per output revolution: 28 for a bare goBILDA/REV motor. */
        public static double MOTOR_TICKS_PER_REV = 28;

        /** Power per tick/second. 1 / (MAX_MOTOR_RPM / 60 * MOTOR_TICKS_PER_REV). */
        public static double VELOCITY_FF = 1.0 / 2800;

        /** Smallest non-zero power, so low targets still actually spin the rollers. */
        public static double MIN_POWER = 0.1;

        /** Blocker servo positions (0..1). Tune live in Dashboard. */
        public static double BLOCKER_OPEN = 0.85;
        public static double BLOCKER_CLOSED = 0.95;
    }
}
