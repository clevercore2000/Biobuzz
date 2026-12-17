package org.firstinspires.ftc.teamcode.sequences;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/**
 * Shooting sequence: prepare (spin up) -> wait for at-speed -> feed for a fixed time -> stop everything.
 *
 * Like the subsystems, this only changes subsystem *states*; the subsystems' own update() writes hardware.
 * Call {@link #update()} every loop BEFORE robot.update().
 */
public class ShootSequence {
    public enum State {
        IDLE,        // nothing running
        SPINNING_UP, // outtake on, waiting for both rollers to reach speed
        READY,       // at speed: shoot() will start feeding
        FEEDING      // blocker open, intake + transfer running for FEED_TIME_S
    }

    private final Robot robot;
    private final ElapsedTime feedTimer = new ElapsedTime();
    private State state = State.IDLE;

    public ShootSequence(Robot robot) {
        this.robot = robot;
    }

    /** Start spinning up the shooter. Ignored if a sequence is already running. */
    public void prepare() {
        if (state != State.IDLE) return;
        robot.outtake.setBlockerOpen(false);
        robot.outtake.setState(Outtake.State.ON);
        state = State.SPINNING_UP;
    }

    /** Open the blocker and feed. Only works once the shooter is at speed (READY). */
    public void shoot() {
        if (state != State.READY) return;
        feedTimer.reset();
        state = State.FEEDING;
    }

    /** Abort at any point: shooter off, intake/transfer off, blocker closed. */
    public void cancel() {
        finish();
    }

    public State getState() { return state; }
    public boolean isActive() { return state != State.IDLE; }
    public boolean isFeeding() { return state == State.FEEDING; }

    public void update() {
        switch (state) {
            case SPINNING_UP:
            case READY:
                // Something else turned the outtake off: drop the sequence.
                if (robot.outtake.getState() == Outtake.State.OFF) {
                    finish();
                    break;
                }
                state = robot.outtake.isAtSpeed() ? State.READY : State.SPINNING_UP;
                break;

            case FEEDING:
                robot.outtake.setBlockerOpen(true);
                robot.intake.setState(Intake.State.ON);
                robot.transfer.setState(Transfer.State.FORWARD);
                robot.transfer.setRearState(Transfer.State.FORWARD);
                if (feedTimer.seconds() >= Constants.Outtake.FEED_TIME_S) finish();
                break;

            case IDLE:
            default:
                break;
        }
    }

    private void finish() {
        robot.outtake.setState(Outtake.State.OFF);
        robot.outtake.setBlockerOpen(false);
        robot.intake.setState(Intake.State.OFF);
        robot.transfer.setState(Transfer.State.OFF);
        robot.transfer.setRearState(Transfer.State.OFF);
        state = State.IDLE;
    }

    public void addTelemetry(Telemetry telemetry) {
        if (state == State.FEEDING) {
            telemetry.addData("Shoot", "FEEDING %.2f / %.2f s",
                    feedTimer.seconds(), Constants.Outtake.FEED_TIME_S);
        } else {
            telemetry.addData("Shoot", state);
        }
    }
}
