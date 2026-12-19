package org.firstinspires.ftc.teamcode.sequences;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/**
 * Shooting sequence: prepare (spin up) -> shoot requested -> wait for at-speed and in position
 * -> feed for a fixed time -> stop everything.
 *
 * Like the subsystems, this only changes subsystem *states*; the subsystems' own update() writes hardware.
 * Call {@link #update(boolean)} every loop BEFORE robot.update().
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
    private final ElapsedTime requestTimer = new ElapsedTime();
    private boolean shotRequested = false;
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

    /**
     * Feed as soon as the shooter is at speed and the robot is in position.
     * @return false if prepare() wasn't called first, so nothing will happen
     */
    public boolean shoot() {
        if (state == State.IDLE) return false;
        if (!shotRequested) {
            shotRequested = true;
            requestTimer.reset();
        }
        return true;
    }

    /** Abort at any point: shooter off, intake/transfer off, blocker closed. */
    public void cancel() {
        finish();
    }

    public State getState() { return state; }
    public boolean isActive() { return state != State.IDLE; }
    /** From the shoot request until feeding ends, is cancelled or times out: the robot must stand still. */
    public boolean isShooting() { return shotRequested; }
    public boolean isFeeding() { return state == State.FEEDING; }

    /** @param inPosition the robot is where it should shoot from */
    public void update(boolean inPosition) {
        switch (state) {
            case SPINNING_UP:
            case READY:
                // Something else turned the outtake off: drop the sequence.
                if (robot.outtake.getState() == Outtake.State.OFF) {
                    finish();
                    break;
                }
                state = robot.outtake.isAtSpeed() ? State.READY : State.SPINNING_UP;
                if (!shotRequested) break;
                if (state == State.READY && inPosition
                        && requestTimer.seconds() >= Constants.Outtake.SETTLE_S) {
                    feedTimer.reset();
                    state = State.FEEDING;
                } else if (requestTimer.seconds() > Constants.Outtake.SHOOT_TIMEOUT_S) {
                    shotRequested = false; // keep spinning, but give the drive back
                }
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
        shotRequested = false;
        state = State.IDLE;
    }

    public void addTelemetry(Telemetry telemetry) {
        if (state == State.FEEDING) {
            telemetry.addData("Shoot", "FEEDING %.2f / %.2f s",
                    feedTimer.seconds(), Constants.Outtake.FEED_TIME_S);
        } else {
            telemetry.addData("Shoot", shotRequested ? state + " (shot requested)" : state);
        }
    }
}
