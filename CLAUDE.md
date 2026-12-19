# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

FTC robot code for the BIOBUZZ (2026-2027) season: the stock FTC SDK 12.0 Android project plus Pedro Pathing 3 / Ivy for autonomous and FTC Dashboard for live tuning. Team code lives in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode`. `FtcRobotController/` is the upstream SDK app (its `external/samples` are useful API references); don't edit it. Build customizations go in `TeamCode/build.gradle`, not `build.common.gradle`.

## Commands

`gradlew` is not executable in git, so run it through `sh`. Language level is Java 8 (no `var`, records, switch expressions).

```sh
sh gradlew :TeamCode:compileDebugJavaWithJavac   # quick compile check
sh gradlew :TeamCode:assembleDebug               # build the APK
sh gradlew :TeamCode:installDebug                # deploy to the adb-connected robot
sh gradlew :TeamCode:lintDebug
```

There are no unit tests and no test dependency. `DriveLimiter` and `pedro.ShootSpots` have an assert-based `main()` self-check to run with `java -ea`. "Tests" are OpModes in `opmodes/test` (currently `@Disabled`), run from the Driver Station on the real robot, so otherwise compiling is the only check available without hardware.

A fresh git worktree needs `local.properties` (gitignored, holds `sdk.dir`) copied from the main checkout.

## Architecture

**State, then update.** `Robot` builds every `Subsystem` and is shared by OpModes. OpModes and sequences only set subsystem *state*; each subsystem's `update()` is the only place that writes to hardware. `robot.update(telemetry)` runs once per loop, last: it updates every subsystem, adds their telemetry and calls `telemetry.update()`. When a Pedro `Follower` drives the chassis, call `robot.updateMechanisms(telemetry)` and then `telemetry.update()` instead. A new subsystem must be added to the list in `Robot`.

**Sequences** (`sequences/`) are non-blocking state machines over subsystem state, updated every loop *before* the robot update. `ShootSequence` owns intake and transfer while `isFeeding()`, so operator code must not write them then.

**TeleOp.** `BaseTeleOp` holds the loop and control scheme (`docs/teleop-controls.md`; keep the two in sync). Subclasses choose the `operator()` gamepad and extend it through hooks (`startPose`, `fixPosition`, `assistAvailable`, `onLoop`) rather than overriding the loop. It drives through the `Follower`, which parks on a `pedro.ShootSpots` spot while the shoot sequence is active. The position reference is the start pose in `ShootSpot`, which with its mirror is also the shoot spot. Only right after an auto does TeleOp start from `pedro.Constants.lastPose`, which every `Follower` from `create()` records (autos need no extra code) and TeleOps clear when they end.

**Outtake.** Everything is in RPM except inside `VelocityController`, which sees 0..1 (`RPM / MAX_MOTOR_RPM`); all gains are in those units. It runs feedforward (battery-voltage compensated) + PI on motors in `RUN_WITHOUT_ENCODER`.

**Autonomous.** The active autos are `Blue`/`RedPreloadAuto` (camera) and `Blue`/`RedSimpleAuto` (no camera). The four classes only pass `(red, useCamera)` to `opmodes/auto/PreloadAuto`, which holds all the logic: `Robot`, `ShootSequence` and the `Follower`, sequenced with Ivy commands (`Scheduler.schedule`). Its loop order is: `look()` (camera), `Scheduler.execute()`, `shoot.update(true)`, `follower.update()`, `robot.updateMechanisms()`, `telemetry.update()`.
- Every auto starts on a shoot spot, shoots its preloads, then parks in the loading zone via `ShootSpots.parkRoute(red, audience)` (start, a waypoint clear of the hive and flowers, park). Its `main()` asserts that each route stays on its own half and clears the hive and flowers, so rerun it after changing waypoints or `Auto.PARK_X/Y`.
- The simple autos start on the side whose hive cell faces up at match start (blue rear, red audience). The camera autos start on the other side as a guess (`audience = useCamera != red`). They drive `LOOK_FORWARD_IN` forward with the intake on and read the Limelight AprilTags for `Auto.LOOK_S` with `ShootSpots.upwardCell()` (tag IDs per manual 9.9; if both cells pass, the one spread wider in the picture wins). If the tags show the other side, `ShootSpots.otherSide()` rewrites the pose (rotated 180°). Then they drive back with the intake on and shoot. With no tags the guessed side is right: they wait `Auto.NO_TAGS_WAIT_S` and park without shooting. If the camera is not working they shoot without parking, because the side is unknown. Commands that depend on the side must be built in `lazy(...)`, after `decideSide()`.
- `shoot.shoot()` is polled every loop until it returns false, and `Constants.Auto.PARK_AT_S` ends shooting regardless. The short drives are raced against a timeout because a Pedro path only finishes within 0.3 in of its end.
- Auto timings and the park spot are in `config.Constants.Auto`. The shoot spots are only configured for blue audience (`config.Constants.ShootSpot`); `ShootSpots` mirrors the other three. The loading zones are rotated by 180° between the alliances, while the shoot spots are mirrored.

**The old autos are a separate stack**, all `@Disabled`. Those in `pedro/` (`BlueAud*`, `BlueRear`, `RedAud*`) use a Pedro `Follower` with Ivy commands (`Scheduler`), not `Robot`. They access motors directly through `hardwareMap`, with their own hardware names and flywheel PIDF, so changes to `HardwareNames`, the subsystems or the outtake gains do not reach them. The code between the `>>> BIOBUZZ drawn path` / `<<<` markers is generated by the BIOBUZZ simulator's "Draw a path" and may be replaced by a re-export.

**Only one owner for the drive motors.** The `Follower` writes them on every update. An OpMode that uses both must build the `Follower` after `Robot` (the two set opposite motor directions) and use `updateMechanisms()` instead of `robot.update()`; see `BaseTeleOp`. Because of those directions, forward is `left_stick_y` for `robot.drive.drive()` but `-left_stick_y` for `follower.manual()`.

**Pose convention.** Pedro field coordinates: inches, 0-144 on both axes; `Pose` headings are in radians (`PoseFactory.degrees()` takes degrees).

## Configuration

- Two classes are named `Constants`: `config.Constants` (mechanism tunables) and `pedro.Constants` (drivetrain, Pinpoint and Foresight config, plus the `Follower` factory `create()`).
- `DriveLimiter` limits chassis acceleration in `MecanumDrive` and in the `Mecanum` built by `pedro.Constants.create()` (Dashboard `Drive`). The tuners deliberately use the plain `Mecanum`.
- `config.Constants` fields are `@Config` and must stay `public static` non-final. Read them on every loop rather than caching them, so Dashboard edits apply live. Dashboard edits are not saved: copy good values back into the source.
- `config.HardwareNames` must match the robot configuration on the Driver Hub. `pedro.Constants` repeats the drive motor names.
- `pedro/Tuning.java` registers the `@Tuner` procedures from `pedro/procedures/` (imported from the Pedro quickstart); results are pasted into `pedro.Constants`.
- Keep the Slothboard dependency: plain FTC Dashboard edits a different copy of the `@Config` classes than the one Sloth runs.
