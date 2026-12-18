package org.firstinspires.ftc.teamcode;

/**
 * Limits how fast the chassis powers may change, in power per second (3 = 0 to full power in 1/3 s).
 * Forward + strafe are limited together as one vector so the direction of travel stays straight;
 * turn is limited separately.
 *
 * Self-check: java -ea DriveLimiter.java
 */
public class DriveLimiter {
    /** Slowest allowed braking, so a bad Dashboard value can't leave the robot unable to stop. */
    private static final double MIN_DECEL = 1;
    /** Longest loop time to act on, so a stalled loop can't cause a power jump. */
    private static final double MAX_DT = 0.1;

    private double forward, strafe, turn;
    private long lastNanos = 0;

    public double forward() { return forward; }
    public double strafe() { return strafe; }
    public double turn() { return turn; }

    /** Drop to zero immediately. */
    public void reset() {
        forward = strafe = turn = 0;
        lastNanos = 0;
    }

    /** Call once per loop. accel applies when speeding up, decel when slowing down or reversing. */
    public void limit(double forward, double strafe, double turn, double accel, double decel) {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0 : (now - lastNanos) / 1e9;
        lastNanos = now;
        limit(forward, strafe, turn, accel, decel, dt);
    }

    private void limit(double forward, double strafe, double turn, double accel, double decel, double dt) {
        dt = Math.min(dt, MAX_DT);
        decel = Math.max(decel, MIN_DECEL);

        double move = fraction(this.forward, this.strafe, forward, strafe, accel * dt, decel * dt);
        this.forward += (forward - this.forward) * move;
        this.strafe += (strafe - this.strafe) * move;
        this.turn += (turn - this.turn) * fraction(this.turn, 0, turn, 0, accel * dt, decel * dt);
    }

    /** How much (0..1) of the way from the current (x, y) to the target may be covered in this step. */
    private static double fraction(double x, double y, double targetX, double targetY,
                                   double accelStep, double decelStep) {
        double distance = Math.hypot(targetX - x, targetY - y);
        if (distance < 1e-9) return 1;
        boolean speedingUp = Math.hypot(targetX, targetY) > Math.hypot(x, y)
                && targetX * x + targetY * y >= 0;
        return Math.min(1, (speedingUp ? accelStep : decelStep) / distance);
    }

    public static void main(String[] args) {
        DriveLimiter l = new DriveLimiter();
        for (int i = 0; i < 10; i++) l.limit(1, 0, -1, 3, 6, 0.01);
        assert near(l.forward, 0.3) && near(l.turn, -0.3) : "ramps up at accel";
        for (int i = 0; i < 4; i++) l.limit(0, 0, 0, 3, 6, 0.01);
        assert near(l.forward, 0.06) && near(l.turn, -0.06) : "slows down at decel";
        l.limit(0, 0, 0, 3, 6, 0.01);
        assert near(l.forward, 0) && near(l.turn, 0) : "reaches zero without overshoot";

        l.forward = 0.6;
        for (int i = 0; i < 10; i++) l.limit(-1, 0, 0, 3, 6, 0.01);
        assert near(l.forward, 0) : "reversal brakes at decel";
        for (int i = 0; i < 10; i++) l.limit(-1, 0, 0, 3, 6, 0.01);
        // Rounding may leave it a hair short of zero, which costs one extra step at decel (0.06 instead of 0.03).
        assert l.forward <= -0.3 + 1e-9 && l.forward >= -0.33 - 1e-9 : "then speeds up at accel";

        l.reset();
        assert l.forward == 0 && l.strafe == 0 && l.turn == 0 : "reset is immediate";
        l.limit(0.8, 0.4, 0, 3, 6, 0.05);
        assert near(l.forward, 2 * l.strafe) && near(Math.hypot(l.forward, l.strafe), 0.15) : "diagonal stays straight";

        l.reset();
        l.limit(1, 0, 0, 3, 6, 5);
        assert near(l.forward, 0.3) : "long loop is capped";
        l.limit(0, 0, 0, 0, 0, 0.1);
        assert near(l.forward, 0.2) : "still stops with decel 0";

        l.reset();
        l.limit(1, 0, 0, 3, 6);
        assert l.forward == 0 : "first call has no elapsed time";
        System.out.println("DriveLimiter OK");
    }

    private static boolean near(double a, double b) { return Math.abs(a - b) < 1e-9; }
}
