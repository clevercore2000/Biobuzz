# TeleOp controls

Two drivers: **"TeleOp - Two Drivers"**.
Backup, deactivated: "TeleOp - One Driver", same buttons, all on gamepad 1. Remove `@Disabled` in `OneDriverTeleOp` to use it.
Code: `BaseTeleOp`. Names are PlayStation; Xbox names in brackets.

## Driver card

| Gamepad 1 - driver | |
|---|---|
| Left stick | drive / strafe |
| Right stick | turn |
| Right trigger (hold) | intake (works on both gamepads) |
| Left bumper (hold) | slow drive |
| Share (Back) | "I'm standing on the nearest shoot spot": fixes the position |

| Gamepad 2 - operator | |
|---|---|
| **Square (X)** | **PREPARE:** spin up, park when close; press again to cancel |
| **Triangle (Y)** | **FIRE:** lock the drive and feed |
| Right trigger (hold) | intake (works on both gamepads) |
| Circle (B, hold) | reverse the intake: clear a jam, spit out extras |
| Cross (A) | open / close the ramp for intaking from flowers |
| Options (Start) | parking assist on / off |

| Rumble | Meaning |
|---|---|
| 1 short | ready to fire: shooter at speed and, if parking, in position |
| light buzz (operator) | Fire pressed without Prepare: nothing happens |
| 2 blips | the robot took over and is parking |
| 1 long | 60 s left: nectar may go into flowers |
| 3 blips | 20 s left: go park |

## Before the match

1. **After an auto:** INIT the TeleOp without moving the robot by hand. It continues from where the auto ended.
   **Without an auto** (practice): place the robot at the start pose before START. Every run starts from there.
2. Check **Alliance** and **Pose** on the Driver Station. D-pad left = blue, right = red.
3. Wrong pose after an auto, or TeleOp restarted mid-match? Put the robot on a shoot spot, facing the hive, and press Share.

## Autonomous

All of them: robot against the wall on a shoot spot of its colour, facing the hive, 4 pollen loaded. They shoot, then park in the loading zone. At `PARK_AT_S` they park whatever happens (Dashboard `Auto`).

| OpMode | Start | When |
|---|---|---|
| **"Auto - Blue Simple"** | rear side (83.5, 135.2) | no camera needed: the cell in front is up at match start (manual 10.3.1) |
| **"Auto - Red Simple"** | audience side (60.5, 8.8) | same |
| **"Auto - Blue Preload"**, **"Auto - Red Preload"** | either side | the camera works out the side and waits for the cell in front to be up |

The Preload autos drive forward (`LOOK_FORWARD_IN`), read the tags, drive back and shoot:
- **Hive tags visible:** goes back right away, shoots and parks.
- **No tags:** takes it as the side whose cell is down (blue audience, red rear), waits until `LOOK_S` in case the partner tips the hive, then goes back, shoots anyway and parks. **If it was on the other side and just couldn't see the tags, it parks the wrong way, across the field.**
- **Camera not working at START:** shoots right away but doesn't move or park. Use the Simple auto instead.

The side isn't known before START, so it can't be checked during INIT. Test the camera at `LOOK_FORWARD_IN` before relying on it.

The Limelight must be called `limelight`, with an AprilTag pipeline (36h11) in slot 0.
**It drives in straight lines and doesn't see other robots.** Agree with your partner on start spots and on who parks first.

## How shooting works

1. The operator presses **Square** (Prepare) on the way to the hive. The shooter spins up.
2. Within the margin of a shoot spot, the robot parks itself and holds there. Further away, the driver keeps driving and the robot takes over on entering the margin.
3. The operator presses **Triangle** (Fire). The sticks are ignored until the shot is over. If Prepare has finished, feeding starts right away; if not, the robot remembers the press and fires when it has. Feeding runs for `FEED_TIME_S`, then everything stops.

- **Driver wants control back** before Triangle: let go of the sticks, then push one clearly (more than halfway). A light touch doesn't interrupt parking.
- **Park again** after the driver took over: Square.
- **Abort:** Square. After a takeover the first press parks again, the second aborts.
- **Not parking?** The "Parking" line on the Driver Station says why, and how far the spot is.
- **Fire never spins up or parks.** Without Prepare it only buzzes. If the robot isn't parking (outside the margin, or the driver took control back), it holds where it is and fires from there.
- **No shot within the timeout** (`Outtake` `SHOOT_TIMEOUT_S`, counted from Triangle): the sticks unlock and the shooter keeps spinning. Press Triangle to try again.
- **Robot parks in the wrong place:** its position has drifted. Press Options to switch the assist off, or stand on a spot and press Share.

Spots: the start pose and its mirror on the other side of the hive. Blue (83.5, 8.8) and (83.5, 135.2); red is the same at x = 60.5 (inches, Pedro coordinates). The robot parks when it is within the margin of the spot in its half (Dashboard `ShootSpot`).

**The robot drives there in a straight line and doesn't see the hive or other robots.** Make sure the way is clear.

## Why it is laid out like this

- **The driver's thumbs never leave the sticks.** Intake and slow drive are under the index fingers.
- **The driver runs the intake**, because collecting is steering into things.
- **The operator's two main buttons are one story:** Square = get ready, Triangle = go. Each does only its own job.
- **Pressing early is fine.** The robot waits for speed and position, so nobody has to watch numbers.
- **Rumble instead of the screen,** so both drivers can keep their eyes on the field.
- **Every automatic step has a way out:** sticks, Square, the timeout and the assist switch.

## Rules behind it

From the BIOBUZZ manual. Check the current version and team updates before an event.

- At most 4 scoring elements in the robot (G407): use Circle to spit out extras.
- Nectar may enter flowers only in the last 60 seconds (G410).
- Only launches into the upward-facing cell tip the hive (10.5.1).

## Tuning (FTC Dashboard)

Dashboard changes are lost on restart: copy good values into `config/Constants.java`.

| Problem | Setting |
|---|---|
| Takes over too early or too late | `ShootSpot` `AUDIENCE_MARGIN_IN`, `REAR_MARGIN_IN` |
| Parks in the wrong place even with a correct pose | `ShootSpot` `X`, `Y`, `HEADING_DEG` (blue audience; the others mirror it) |
| Fire gives up before the robot is ready | raise `Outtake` `SHOOT_TIMEOUT_S` |
| Parked but never shoots | raise `ShootSpot` `TOLERANCE_IN`, `TOLERANCE_DEG`, `MAX_SPEED_IN_S` |
| Wobbles while holding | raise `Drive` `AUTO_ACCEL` |
| Shoots while still rolling (assist off) | raise `Outtake` `SETTLE_S` |
| Ramp opens or closes too far, or the wrong way | `Intake` `RAMP_OPEN`, `RAMP_CLOSED` (swap which is larger to reverse it) |
| The two ramp servos don't line up | `Intake` `RAMP_2_TRIM` |
| Slow drive too slow or too fast | `Drive` `SLOW_SCALE` |

## Practice

1. Driver alone: collect and stop on a line, then the same with slow drive.
2. Operator alone, robot on a spot: Square, wait for the rumble, Triangle. Then cancel at each stage.
3. Together: collect 4, call "ready" for Square on the way back, let the robot park, shoot.
4. Failure drill: assist off, then shoot from a spot by eye.
5. Full 2-minute runs, using the rumbles for nectar and parking.
