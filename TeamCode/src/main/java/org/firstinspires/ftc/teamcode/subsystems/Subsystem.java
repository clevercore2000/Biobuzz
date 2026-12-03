package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * A robot mechanism that owns its own hardware.
 * OpModes change a subsystem's state; {@link #update()} is the only place that writes to hardware.
 */
public interface Subsystem {
    /** Called once per loop: apply the current state to the hardware. */
    void update();

    /** Return to a safe, idle state. */
    void stop();

    /** Report the subsystem's state. */
    void addTelemetry(Telemetry telemetry);
}
