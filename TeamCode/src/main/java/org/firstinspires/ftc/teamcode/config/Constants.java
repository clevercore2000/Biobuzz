package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

public final class Constants {
    private Constants() {}

    /** Chassis acceleration limits, in power per second (3 = 0 to full power in 1/3 s). */
    @Config("Drive")
    public static class Drive {
        /** Driver control: speeding up. */
        public static double ACCEL = 3;
        /** Driver control: slowing down or reversing. */
        public static double DECEL = 6;
        /** Pedro paths and holds: speeding up. Too low delays path corrections and makes holds wobble. */
        public static double AUTO_ACCEL = 5;
    }

    @Config("Intake")
    public static class Intake {
        public static double INTAKE_POWER = 1;
    }

    @Config("Transfer")
    public static class Transfer {
        public static double TRANSFER_POWER = 1;
        public static double REAR_SERVO_POWER = 1;
    }

    @Config("Outtake")
    public static class Outtake {
        /** Targets in RPM (easy to read). Converted to 0..1 only inside Outtake.Roller.update(). */
        public static double FRONT_TARGET_RPM = 2500;
        public static double BACK_TARGET_RPM = 1750;

        /** 1.0 in controller units = this many RPM. Used ONLY for the RPM -> 0..1 conversion. */
        public static double MAX_MOTOR_RPM = 6000;
        public static double MOTOR_TICKS_PER_REV = 28;

        /*
         * ALL GAINS BELOW ARE IN 0..1 UNITS (target and measured are RPM / MAX_MOTOR_RPM).
         * kS = constant power to overcome friction.
         * kV = 1 means "base power = target / 6000".
         * kP = 2 means an error of 0.05 (300 RPM) adds 0.1 power.
         */
        public static double FRONT_kS = 0.15;
        public static double FRONT_kV = 1.45;
        public static double FRONT_kP = 7;
        public static double FRONT_kI = 1.2;

        /** Tuned 12/12/2026: 800-3000 RPM all settle within ~50 RPM. kP 5 oscillates. */
        public static double BACK_kS = 0;
        public static double BACK_kV = 1.67;
        public static double BACK_kP = 1.2;
        public static double BACK_kI = 0.2;

        /** Max power the I term may add. */
        public static double I_MAX = 0.15;
        /** I only integrates when within this many RPM of target (prevents spin-up overshoot). */
        public static double I_ZONE_RPM = 200;

        /** Scales kS and kV by NOMINAL_VOLTAGE / battery so speed holds as the battery drains. */
        public static boolean USE_VOLTAGE_COMP = true;
        /** Battery voltage that kS and kV were tuned at (back gains were tuned at ~11.2 V). */
        public static double NOMINAL_VOLTAGE = 12;

        /** Rollers count as "at speed" when within this many RPM of the target... */
        public static double AT_SPEED_TOLERANCE_RPM = 100;
        /** ...continuously for this long. */
        public static double AT_SPEED_HOLD_S = 0.1;

        /** Blocker servo positions (0..1). Tune live in Dashboard. */
        public static double BLOCKER_OPEN = 0.85;
        public static double BLOCKER_CLOSED = 0.95;

        /** Shoot sequence: how long the blocker stays open with intake + transfer feeding. */
        public static double FEED_TIME_S = 1.5;
    }
}
