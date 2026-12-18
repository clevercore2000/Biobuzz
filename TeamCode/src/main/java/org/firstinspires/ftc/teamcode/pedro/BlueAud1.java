package org.firstinspires.ftc.teamcode.pedro;
import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static com.pedropathing.ivy.pedro.PedroCommands.*;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.List;
import java.util.ArrayList;

/** Blue alliance AUTO for Blue audience, drawn in the BIOBUZZ simulator with "Draw a path" (Pedro Pathing 3 + Ivy). */
@Autonomous(name = "BlueAud1", group = "BIOBUZZ")
public class BlueAud1 extends OpMode {
    private Follower follower;
    @Override public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(drawn0);
        follower.update();
    }
    @Override public void start() {
        schedule(drawnPath());
    }
    @Override public void loop() {
        follower.update();
        Scheduler.execute();
        Pose p = follower.pose();
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.update();
    }
    // >>> BIOBUZZ drawn path – made with "Draw a path" in the BIOBUZZ simulator. Draw it again there, or change it here.
    // Pedro coordinates in inches (0–144), headings in degrees. These are exact field spots for this alliance.
    private final PoseFactory drawnDeg = PoseFactory.degrees();
    private final Pose drawn0 = drawnDeg.of(83.5, 8.8, 90.0);   // where the AUTO above ends
    private final Pose drawn1 = drawnDeg.of(82.5, 133.0, -90.0);
    private final Pose drawn2 = drawnDeg.of(82.5, 126.5, 0.0);
    private final Pose drawn3 = drawnDeg.of(125.0, 134.0, 0.7);
    private final Pose drawn4 = drawnDeg.of(133.5, 134.5, 3.4);
    private final Pose drawn5 = drawnDeg.of(130.5, 26.0, 3.4);
    private final Pose drawn6 = drawnDeg.of(134.0, 26.0, 0.0);
    private final Pose drawn3c = drawnDeg.of(105.8, 133.8, 0);   // bends the line into drawn3
    private final Pose drawn5c = drawnDeg.of(93.8, 107.5, 0);   // bends the line into drawn5

    /** The drawn path: each drive, then what the robot does at that point. */
    private Command drawnPath() {
        return sequential(
               // instant(() -> limelightOnDrawn(0)),
                //waitUntil(() -> drawnCheckHive(1.0)),
                follow(follower, line(drawn0, drawn1).linear(drawn0, drawn1)),
                instant(() -> flywheelOnDrawn(2400)),
                waitMs(1500),
                instant(() -> launchAllDrawn()),
                waitUntil(() -> doneLaunchingDrawn()),
                follow(follower, line(drawn1, drawn2).linear(drawn1, drawn2)),
                instant(() -> flywheelStopDrawn()),
                instant(() -> intakeOnDrawn()),
                instant(() -> transferRunDrawn(1.00)),
                follow(follower, curve(drawn2, drawn3c, drawn3).tangent()),
                waitMs(500),
                follow(follower, line(drawn3, drawn4).tangent()),
                waitMs(500),
                instant(() -> transferStopDrawn()),
                instant(() -> intakeOffDrawn()),
                follow(follower, path(curve(drawn4, drawn5c, drawn5).constant(drawn4),
                        line(drawn5, drawn6).tangent())),
                instant(() -> intakeOffDrawn()),
                instant(() -> transferStopDrawn()));
    }

    // What the robot does at the drawn points. The names are the ones in your robot configuration (Driver Hub) – change them here or in the simulator.
    private static final String DRAWN_INTAKE = "in";
    private static final String DRAWN_TRANSFER = "trans";
    private static final String DRAWN_FRONTOUTTAKE = "of";
    private static final String DRAWN_REAROUTTAKE = "ob";
    private static final String DRAWN_LIMELIGHT = "lm";
    private void intakeOnDrawn() { hardwareMap.get(DcMotorEx.class, DRAWN_INTAKE).setPower(1.0); }
    private void intakeOffDrawn() { hardwareMap.get(DcMotorEx.class, DRAWN_INTAKE).setPower(0); }
    private static final double DRAWN_FLYWHEEL_TICKS_PER_REV = 28;   // encoder ticks per flywheel turn
    private static final double DRAWN_FLY_P = 10, DRAWN_FLY_I = 3, DRAWN_FLY_D = 0, DRAWN_FLY_F = 11.7;   // velocity PIDF (robot card → PID tuning)
    /** Spin the flywheel at this many RPM: the motor's own velocity PIDF holds the speed. */
    private void flywheelOnDrawn(double rpm) {
        DcMotorEx m1 = hardwareMap.get(DcMotorEx.class, DRAWN_FRONTOUTTAKE);
        m1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        m1.setVelocityPIDFCoefficients(DRAWN_FLY_P, DRAWN_FLY_I, DRAWN_FLY_D, DRAWN_FLY_F);
        m1.setVelocity(rpm * DRAWN_FLYWHEEL_TICKS_PER_REV / 60.0);   // ticks per second

        DcMotorEx m2 = hardwareMap.get(DcMotorEx.class, DRAWN_REAROUTTAKE);
        m2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        m2.setVelocityPIDFCoefficients(DRAWN_FLY_P, DRAWN_FLY_I, DRAWN_FLY_D, DRAWN_FLY_F);
        m2.setVelocity(rpm * DRAWN_FLYWHEEL_TICKS_PER_REV / 60.0);
    }
    private void flywheelStopDrawn() {
        hardwareMap.get(DcMotorEx.class, DRAWN_FRONTOUTTAKE).setVelocity(0);
        hardwareMap.get(DcMotorEx.class, DRAWN_REAROUTTAKE).setVelocity(0);
    }
    private void transferRunDrawn(double power) { hardwareMap.get(DcMotorEx.class, DRAWN_TRANSFER).setPower(power); }
    private void transferStopDrawn() { hardwareMap.get(DcMotorEx.class, DRAWN_TRANSFER).setPower(0); }
    // Launch all: run the transfer into the spinning flywheel for DRAWN_LAUNCH_MS (turn the flywheel on before this point)
    private static final long DRAWN_LAUNCH_MS = 1600;
    private long drawnLaunchAt = 0;
    private void launchAllDrawn() { transferRunDrawn(1.0); drawnLaunchAt = System.currentTimeMillis(); }
    private boolean doneLaunchingDrawn() {
        if (System.currentTimeMillis() - drawnLaunchAt < DRAWN_LAUNCH_MS) return false;
        transferStopDrawn();
        return true;
    }
    private void limelightOnDrawn(int pipeline) {
        Limelight3A ll = hardwareMap.get(Limelight3A.class, DRAWN_LIMELIGHT);
        ll.pipelineSwitch(pipeline);
        ll.start();
    }
    private void limelightOffDrawn() { hardwareMap.get(Limelight3A.class, DRAWN_LIMELIGHT).stop(); }
    // ---- Limelight: "Look for AprilTags" and "Hive up or down?" (AprilTag pipeline, 36h11 family) ----
    // Tag clusters under OUR hive's two cells (FTC SDK 12.0 tag library – check them against your printed field):
    //   red: audience-side cell 34-37, rear-side cell 30-33 · blue: audience-side cell 38-41, rear-side cell 42-45
    private static final boolean DRAWN_RED = false;
    private static final int[][] DRAWN_CELL_TAGS = DRAWN_RED
            ? new int[][] {{34, 35, 36, 37}, {30, 31, 32, 33}} : new int[][] {{38, 39, 40, 41}, {42, 43, 44, 45}};
    private static final int DRAWN_MIN_TAGS = 2;       // a cell reads UP with at least 2 of its 4 tags in view, right-side up
    private static final double DRAWN_STEADY_S = 0.25; // ...seen this long (a tipping hive won't count)
    private boolean drawnHiveUp = false;               // answer of the last "Hive up or down?" – "Launch all (only if UP)" uses it
    private ElapsedTime drawnLookTimer = null;
    private List<LLResultTypes.FiducialResult> drawnTags() {
        Limelight3A ll = hardwareMap.get(Limelight3A.class, DRAWN_LIMELIGHT);
        if (drawnLookTimer == null) { ll.start(); drawnLookTimer = new ElapsedTime(); }
        LLResult r = ll.getLatestResult();
        return (r != null && r.isValid()) ? r.getFiducialResults() : new ArrayList<LLResultTypes.FiducialResult>();
    }
    private static int drawnCellOf(int id) {
        for (int c = 0; c < 2; c++) for (int t : DRAWN_CELL_TAGS[c]) if (t == id) return c;
        return -1;   // not one of our hive's tags
    }
    /** "Look for AprilTags": done as soon as the Limelight sees any AprilTag, or after maxS seconds. */
    private boolean drawnLookForTags(double maxS) {
        List<LLResultTypes.FiducialResult> tags = drawnTags();
        if (tags.isEmpty() && drawnLookTimer.seconds() < maxS) return false;
        StringBuilder ids = new StringBuilder();
        for (LLResultTypes.FiducialResult f : tags) ids.append(ids.length() > 0 ? ", " : "").append(f.getFiducialId());
        telemetry.addData("AprilTags in view", tags.isEmpty() ? "none" : ids.toString());
        telemetry.update();
        drawnLookTimer = null;
        return true;
    }
    /** "Hive up or down?": reads the cluster of OUR cell in front of the robot (the one nearest the middle of the picture).
     *  UP = at least DRAWN_MIN_TAGS of its 4 tags in view and right-side up (lowest ID to the left of the highest ID).
     *  A DOWN cell's cluster is edge-on, so seeing none of our hive's tags for maxS seconds also means DOWN. */
    private boolean drawnCheckHive(double maxS) {
        int[] count = new int[2], low = {999, 999}, high = {-1, -1};
        double[] sumX = new double[2], lowX = new double[2], highX = new double[2];
        for (LLResultTypes.FiducialResult f : drawnTags()) {
            int id = f.getFiducialId(), c = drawnCellOf(id);
            if (c < 0) continue;
            double x = f.getTargetXDegrees();
            count[c]++; sumX[c] += x;
            if (id < low[c]) { low[c] = id; lowX[c] = x; }
            if (id > high[c]) { high[c] = id; highX[c] = x; }
        }
        int front = -1;
        for (int c = 0; c < 2; c++)
            if (count[c] > 0 && (front < 0 || Math.abs(sumX[c] / count[c]) < Math.abs(sumX[front] / count[front]))) front = c;
        double t = drawnLookTimer.seconds();
        if (!((front >= 0 && t >= DRAWN_STEADY_S) || t >= maxS)) return false;   // keep looking
        drawnHiveUp = front >= 0 && count[front] >= DRAWN_MIN_TAGS && lowX[front] < highX[front];
        telemetry.addData("Hive cell in front", front < 0 ? "DOWN (no tags of our hive in view)"
                : (drawnHiveUp ? "UP" : "DOWN") + " (" + count[front] + " of 4 tags" + (lowX[front] < highX[front] ? "" : ", upside down") + ")");
        telemetry.update();
        drawnLookTimer = null;
        return true;
    }
    /** "Launch all (only if UP)": launches only when the last hive check read UP – otherwise keeps the POLLEN. */
    private void launchAllIfUpDrawn() {
        if (drawnHiveUp) launchAllDrawn();
        else { telemetry.addLine("Hive cell in front is DOWN – keeping the POLLEN"); telemetry.update(); }
    }
    // <<< BIOBUZZ drawn path
}
