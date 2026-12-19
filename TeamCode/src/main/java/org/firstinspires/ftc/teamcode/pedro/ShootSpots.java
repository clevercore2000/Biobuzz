package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.config.Constants.Auto;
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

    /**
     * Preload auto: start, a point clear of the hive and flowers, and the parking spot in the loading zone.
     * Unlike the shoot spots, the loading zones are not mirrored: red's field side is blue's rotated by 180 degrees.
     */
    public static Pose[] parkRoute(boolean red, boolean audience) {
        Pose start = audience ? audience(red) : rear(red);
        boolean nearZone = audience != red;
        double viaX = nearZone ? ShootSpot.X : 115, viaY = nearZone ? 24 : 114;
        return new Pose[] {start, forAlliance(red, viaX, viaY, start), forAlliance(red, Auto.PARK_X, Auto.PARK_Y, start)};
    }

    /** The same place relative to the robot's start, if it started on the other side: rotated by 180 degrees. */
    public static Pose otherSide(Pose p, boolean red) {
        return new Pose(2 * audience(red).x() - p.x(), FIELD - p.y(), p.heading() + Math.PI);
    }

    /**
     * Which of our hive cells faces up in front of the camera: true = audience, false = rear, null = none.
     * Needs two tags of a cell with the lowest ID on the left. The far cell can also be in view, but reversed.
     * If both cells pass, the one spread wider in the picture is nearer, so it is the one in front.
     *
     * @param x horizontal position of each tag in the picture, larger = further right
     */
    public static Boolean upwardCell(boolean red, int[] ids, double[] x) {
        Boolean best = null;
        double bestSpan = 0;
        for (boolean audience : new boolean[] {true, false}) {
            int first = red ? (audience ? 34 : 30) : (audience ? 38 : 42); // manual 9.9, four IDs per cell
            int low = -1, high = -1;
            for (int i = 0; i < ids.length; i++) {
                if (ids[i] < first || ids[i] >= first + 4) continue;
                if (low < 0 || ids[i] < ids[low]) low = i;
                if (high < 0 || ids[i] > ids[high]) high = i;
            }
            if (low != high && x[high] - x[low] > bestSpan) {
                best = audience;
                bestSpan = x[high] - x[low];
            }
        }
        return best;
    }

    private static Pose forAlliance(boolean red, double blueX, double blueY, Pose start) {
        return new Pose(red ? FIELD - blueX : blueX, red ? FIELD - blueY : blueY, start.heading());
    }

    /** Self-check, run off the robot with the compiled classes and Pedro core on the classpath (java -ea). */
    public static void main(String[] args) {
        assert same(audience(false), 83.5, 8.8, 90) : "blue audience";
        assert same(rear(false), 83.5, 135.2, -90) : "blue rear";
        assert same(audience(true), 60.5, 8.8, 90) : "red audience";
        assert same(rear(true), 60.5, 135.2, -90) : "red rear";

        assert same(nearest(new Pose(80, 60), false), 83.5, 8.8, 90) : "nearest audience";
        assert same(nearest(new Pose(80, 84), false), 83.5, 135.2, -90) : "nearest rear";

        assert same(otherSide(audience(false), false), 83.5, 135.2, -90) : "blue start on the other side";
        assert same(otherSide(rear(true), true), 60.5, 8.8, 90) : "red start on the other side";
        assert same(otherSide(new Pose(84.5, 20.8, Math.toRadians(95)), false), 82.5, 123.2, -85) : "after driving forward";

        assert upwardCell(false, new int[] {43, 42, 45}, new double[] {-5, -9, 6}) == Boolean.FALSE : "blue rear";
        assert upwardCell(false, new int[] {38, 39}, new double[] {-5, 5}) == Boolean.TRUE : "blue audience";
        assert upwardCell(true, new int[] {34, 37}, new double[] {-5, 5}) == Boolean.TRUE : "red audience";
        assert upwardCell(true, new int[] {30, 31}, new double[] {-5, 5}) == Boolean.FALSE : "red rear";
        assert upwardCell(false, new int[] {41, 38, 42, 43}, new double[] {-5, 5, -8, -3}) == Boolean.FALSE : "ignores the far cell";
        assert upwardCell(false, new int[] {38, 39, 42, 45}, new double[] {1, 3, -20, 20}) == Boolean.FALSE : "nearer cell wins";
        assert upwardCell(false, new int[] {42, 45, 38, 39}, new double[] {-1, 1, -20, 20}) == Boolean.TRUE : "not audience-first";
        assert upwardCell(false, new int[] {41, 38}, new double[] {-5, 5}) == null : "only the far cell";
        assert upwardCell(false, new int[] {42}, new double[] {0}) == null : "one tag is not enough";
        assert upwardCell(false, new int[] {34, 37}, new double[] {-5, 5}) == null : "other alliance";
        assert upwardCell(false, new int[0], new double[0]) == null : "no tags";

        for (int i = 0; i < 4; i++) {
            boolean red = i < 2, audience = i % 2 == 0;
            Pose[] route = parkRoute(red, audience);
            double heading = audience ? 90 : -90;
            assert same(route[0], red ? 60.5 : 83.5, audience ? 8.8 : 135.2, heading) : "starts on a shoot spot";
            assert same(route[2], red ? 10 : 134, red ? 108 : 36, heading) : "ends in the loading zone";
            for (int leg = 0; leg < 2; leg++) for (double t = 0; t <= 1; t += 0.01) {
                double x = route[leg].x() + t * (route[leg + 1].x() - route[leg].x());
                double y = route[leg].y() + t * (route[leg + 1].y() - route[leg].y());
                assert red ? x <= 63 : x >= 81 : "stays on its own half"; // robot up to 18 in wide
                // Hive frame: 49.5 x 39 in around the center; 9 in is half an 18 in robot.
                assert Math.abs(x - 72) > 24.75 + 9 || Math.abs(y - 72) > 19.5 + 9 : "clears the hive";
                // Flowers on the walls, about 6 x 6 in (measured on manual figure 9-2).
                double[][] flowers = {{96, 0}, {48, 144}, {0, 48}, {144, 96}};
                for (double[] f : flowers) {
                    boolean onSideWall = f[0] == 0 || f[0] == 144;
                    assert Math.abs(x - f[0]) > 9 + (onSideWall ? 6 : 3)
                            || Math.abs(y - f[1]) > 9 + (onSideWall ? 3 : 6) : "clears the flowers";
                }
            }
        }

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
