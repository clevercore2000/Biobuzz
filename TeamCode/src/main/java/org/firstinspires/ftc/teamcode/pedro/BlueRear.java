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
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;

/** Blue alliance AUTO for Blue rear, drawn in the BIOBUZZ simulator with "Draw a path" (Pedro Pathing 3 + Ivy). */
@Disabled
@Autonomous(name = "BlueRear", group = "BIOBUZZ")
public class BlueRear extends OpMode {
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
    private final Pose drawn0 = drawnDeg.of(83.5, 135.3, -90.0);   // start
    private final Pose drawn1 = drawnDeg.of(83.5, 133.0, -90.0);
    private final Pose drawn2 = drawnDeg.of(107.5, 94.5, -85.5);
    private final Pose drawn3 = drawnDeg.of(121.0, 46.5, -33.7);
    private final Pose drawn4 = drawnDeg.of(132.5, 37.0, -61.3);
    private final Pose drawn2c = drawnDeg.of(105.5, 119.8, 0);   // bends the line into drawn2
    private final Pose drawn3c = drawnDeg.of(113.5, 51.5, 0);   // bends the line into drawn3
    private final Pose drawn4c = drawnDeg.of(128.3, 44.8, 0);   // bends the line into drawn4

    /** The drawn path: each drive, then what the robot does at that point. */
    private Command drawnPath() {
        return sequential(
                instant(() -> flywheelOnDrawn(2400)),
                instant(() -> launchAllDrawn()),
                waitUntil(() -> doneLaunchingDrawn()),
                follow(follower, line(drawn0, drawn1).tangent()),
                instant(() -> flywheelStopDrawn()),
                follow(follower, path(curve(drawn1, drawn2c, drawn2).tangent(),
                     curve(drawn2, drawn3c, drawn3).tangent())),
                instant(() -> intakeOnDrawn()),
                instant(() -> transferRunDrawn(1.00)),
                follow(follower, curve(drawn3, drawn4c, drawn4).tangent()),
                instant(() -> transferStopDrawn()),
                instant(() -> intakeOffDrawn()));
    }

    // What the robot does at the drawn points. The names are the ones in your robot configuration (Driver Hub) – change them here or in the simulator.
    private static final String DRAWN_INTAKE = "in";
    private static final String DRAWN_TRANSFER = "trans";
    private static final String DRAWN_FRONTOUTTAKE = "of";
    private static final String DRAWN_REAROUTTAKE = "ob";
    private void intakeOnDrawn() { hardwareMap.get(DcMotorEx.class, DRAWN_INTAKE).setPower(1.0); }
    private void intakeOffDrawn() { hardwareMap.get(DcMotorEx.class, DRAWN_INTAKE).setPower(0); }
    private static final double DRAWN_FLYWHEEL_TICKS_PER_REV = 28;   // encoder ticks per flywheel turn
    private static final double DRAWN_FLY_P = 10, DRAWN_FLY_I = 3, DRAWN_FLY_D = 0, DRAWN_FLY_F = 11.7;   // velocity PIDF (robot card → PID tuning)
    /** Spin the flywheel at this many RPM: the motor's own velocity PIDF holds the speed. */
    private void flywheelOnDrawn(double rpm) {
        DcMotorEx m1 = hardwareMap.get(DcMotorEx.class, DRAWN_FRONTOUTTAKE);
        DcMotorEx m2 = hardwareMap.get(DcMotorEx.class, DRAWN_REAROUTTAKE);
        m1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        m1.setVelocityPIDFCoefficients(DRAWN_FLY_P, DRAWN_FLY_I, DRAWN_FLY_D, DRAWN_FLY_F);
        m1.setVelocity(rpm * DRAWN_FLYWHEEL_TICKS_PER_REV / 60.0);   // ticks per second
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
    // <<< BIOBUZZ drawn path
}
