package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.config.Constants.ShootSpot;

/**
 * The two places each alliance shoots from: one on the audience side of the hive, one on the rear side.
 * Only blue audience is configured (Dashboard "ShootSpot"); the other three are mirror images of it.
 */
public final class ShootSpots {
    private ShootSpots() {}

    public static final double FIELD = 144;

    public static Pose audience(boolean red) {
        double heading = Math.toRadians(ShootSpot.HEADING_DEG);
        return red
                ? new Pose(FIELD - ShootSpot.X, ShootSpot.Y, Math.PI - heading)
                : new Pose(ShootSpot.X, ShootSpot.Y, heading);
    }

    public static Pose rear(boolean red) {
        Pose a = audience(red);
        return new Pose(a.x(), FIELD - a.y(), -a.heading());
    }

    public static Pose nearest(Pose robot, boolean red) {
        Pose a = audience(red), r = rear(red);
        return robot.distance(a) <= robot.distance(r) ? a : r;
    }

    /** The nearest spot if the robot is inside that side's margin, otherwise null. */
    public static Pose inRange(Pose robot, boolean red) {
        Pose spot = nearest(robot, red);
        boolean audienceSide = spot.y() < FIELD / 2;
        return robot.distance(spot) <= (audienceSide ? ShootSpot.AUDIENCE_MARGIN_IN : ShootSpot.REAR_MARGIN_IN)
                ? spot : null;
    }

    /** Self-check, run off the robot with the compiled classes and Pedro core on the classpath (java -ea). */
    public static void main(String[] args) {
        assert same(audience(false), 83.5, 8.8, 90) : "blue audience";
        assert same(rear(false), 83.5, 135.2, -90) : "blue rear";
        assert same(audience(true), 60.5, 8.8, 90) : "red audience";
        assert same(rear(true), 60.5, 135.2, -90) : "red rear";

        assert same(nearest(new Pose(80, 60), false), 83.5, 8.8, 90) : "nearest audience";
        assert same(nearest(new Pose(80, 84), false), 83.5, 135.2, -90) : "nearest rear";

        ShootSpot.AUDIENCE_MARGIN_IN = 10;
        ShootSpot.REAR_MARGIN_IN = 20;
        assert inRange(new Pose(83.5, 18.7), false) != null : "just inside audience margin";
        assert inRange(new Pose(83.5, 18.9), false) == null : "just outside audience margin";
        assert same(inRange(new Pose(83.5, 115.3), false), 83.5, 135.2, -90) : "rear has its own margin";
        assert inRange(new Pose(83.5, 115.1), false) == null : "just outside rear margin";
        assert inRange(new Pose(83.5, 8.8), true) == null : "the other alliance's spot doesn't count";
        ShootSpot.AUDIENCE_MARGIN_IN = ShootSpot.REAR_MARGIN_IN = 100;
        assert same(inRange(new Pose(83.5, 80), false), 83.5, 135.2, -90) : "overlapping margins use the robot's half";
        System.out.println("ShootSpots OK");
    }

    private static boolean same(Pose p, double x, double y, double headingDeg) {
        return p != null && Math.abs(p.x() - x) < 1e-6 && Math.abs(p.y() - y) < 1e-6
                && Math.abs(Angle.normalizeSigned(p.heading() - Math.toRadians(headingDeg))) < 1e-6;
    }
}
