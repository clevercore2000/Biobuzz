# TeleOp controls

Two drivers: **"TeleOp - Two Drivers"**. Backup: **"TeleOp - One Driver"**, same buttons, all on gamepad 1.
Code: `BaseTeleOp`. Names are PlayStation; Xbox names in brackets.

## Driver card

| Gamepad 1 - driver | |
|---|---|
| Left stick | drive / strafe |
| Right stick | turn |
| Right trigger (hold) | intake |
| Left bumper (hold) | slow drive |
| Share (Back) | "I'm standing on the nearest shoot spot": fixes the position |

| Gamepad 2 - operator | |
|---|---|
| Square (X) | prepare the shooter; press again to cancel |
| Triangle (Y) | lock the drive and shoot |
| Circle (B, hold) | reverse the intake: clear a jam, spit out extras |
| Options (Start) | parking assist on / off |

| Rumble | Meaning |
|---|---|
| 1 short | shooter ready |
| 2 blips | the robot took over and is parking |
| 1 long | 60 s left: nectar may go into flowers |
| 3 blips | 20 s left: go park |

## Before the match

1. INIT the TeleOp after autonomous. Don't move the robot by hand in between: it continues from where autonomous ended.
2. Check **Alliance** and **Pose** on the Driver Station. D-pad left = blue, right = red.
3. Wrong pose? Put the robot on a shoot spot, facing the hive, and press Share.

## How shooting works

1. The operator presses **Square** on the way to the hive. The shooter spins up.
2. Within the margin of a shoot spot, the robot parks itself and holds there. Further away, the driver keeps driving and the robot takes over on entering the margin.
3. The operator presses **Triangle**. The sticks are ignored until the shot is over. Feeding starts once the shooter is at speed and the robot is in position, runs for 1.5 s, then everything stops.

- **Driver wants control back** before Triangle: let go of the sticks, then move one.
- **Abort at any time:** Square.
- **Triangle away from a spot** shoots from where the robot is. Triangle without Square spins up first.
- **No shot after 3 s:** the sticks unlock and the shooter keeps spinning. Press Triangle to try again.
- **Robot parks in the wrong place:** its position has drifted. Press Options to switch the assist off, or stand on a spot and press Share.

Spots (inches, Pedro coordinates): blue (83.5, 8.8) and (83.5, 135.2); red is the same at x = 60.5.

## Why it is laid out like this

- **The driver's thumbs never leave the sticks.** Intake and slow drive are under the index fingers.
- **The driver runs the intake**, because collecting is steering into things.
- **The operator's two main buttons are one story:** Square = get ready, Triangle = go.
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
| Parked but never shoots | raise `ShootSpot` `TOLERANCE_IN`, `TOLERANCE_DEG`, `MAX_SPEED_IN_S` |
| Wobbles while holding | raise `Drive` `AUTO_ACCEL` |
| Shoots while still rolling (assist off) | raise `Outtake` `SETTLE_S` |
| Slow drive too slow or too fast | `Drive` `SLOW_SCALE` |

## Practice

1. Driver alone: collect and stop on a line, then the same with slow drive.
2. Operator alone, robot on a spot: Square, wait for the rumble, Triangle. Then cancel at each stage.
3. Together: collect 4, call "ready" for Square on the way back, let the robot park, shoot.
4. Failure drill: assist off, then shoot from a spot by eye.
5. Full 2-minute runs, using the rumbles for nectar and parking.
