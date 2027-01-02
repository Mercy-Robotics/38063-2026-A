# Kinetic dashboard (laptop app)

Kinetic shows what the robot is doing, live, over the robot's Wi-Fi. It is for practice and the pit.
**Never during a match** (rules R704 and R904): see [Competition mode](#competition-mode).
The robot behaves the same with or without the laptop. The Driver Station is always the emergency stop.

Our code is checked against Kinetic **1.9.40** (`DashboardSetup.CHECKED_KINETIC_VERSION`). Kinetic's own guides are in its **Help** menu.

**Contents**

* [Our Kinetic code](#our-kinetic-code)
* [What the robot sends](#what-the-robot-sends)
* [Team layout](#team-layout)
* [Tunables](#tunables)
* [Flywheel control](#flywheel-control)
* [Flywheel PIDF](#flywheel-pidf)
* [Shot table with the Shooter Tuner](#shot-table-with-the-shooter-tuner)
* [Mechanism Tuning](#mechanism-tuning)
* [Kinetic Drive Tuning](#kinetic-drive-tuning)
* [Auto Builder](#auto-builder)
* [Hubs card](#hubs-card)
* [Printed controller sheet](#printed-controller-sheet)
* [Logs](#logs)
* [Checklists on the Test Day page](#checklists-on-the-test-day-page)
* [Competition mode](#competition-mode)
* [After a Kinetic update](#after-a-kinetic-update)
* [Kinetic checks to do later](#kinetic-checks-to-do-later)

## Our Kinetic code

Folder `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/dashboard/`. It never throws into robot code and does nothing in competition mode.

| File | What it does |
|---|---|
| `DashboardSetup` | Runs once at robot app start: field frame, robot outline, tunables, controller labels, route and alliance choosers. |
| `DashboardHooks` | Every value our code sends. |
| `RouteMenuSync`, `AutoPlan` | The route dropdown, the alliance chip and the route drawn on the **Field** card. |
| `ControlLabels` | The gamepad labels (same words as [`CONTROLS.md`](CONTROLS.md)). |
| `EventLog` | Event lines for the Kinetic log. |
| `RobotDrawings`, `LimelightInputs` | The shot, gate and shovel drawings; the camera values. |

Never edit `TeamCode/src/main/java/com/kinetic/`: it is Kinetic's own copy.

## What the robot sends

| Topic | What it is | Sent by |
|---|---|---|
| `Robot/LoopMs`, `LoopMsP95`, `LoopMsMax`, `LoopHz` | loop time (ms, Hz) | OpModes that drive or shoot |
| `Robot/Status`, `Robot/StatusLevel` | ok / info / warn / error | app start, main OpModes |
| `Robot/HeadingDeg` | heading (deg, counter-clockwise +) | Manual TeleOp, pose OpModes |
| `Field/Robot`, `Robot/Velocity` | pose (in, Pedro frame) and speed | BioBuzzRobot, Auto Route Picker |
| `Field/Start`, `Field/Target`, `Field/Path`, `Field/Auto`, `Field/AutoStep` | start, target (dashed outline), path, route plan, step running now | Auto Route Picker, auto-score |
| `Auto/Route`, `Match/Alliance` | route dropdown and **Red / Blue** chip; laptop and gamepad can both change them, the last change wins. After a restart of the robot app the alliance counts only once RED or BLUE was pressed on the gamepad | app start, Auto Route Picker INIT |
| `Auto/Set`, `Title`, `Placement`, `Park`, `Errors`, `Warnings` | route menu text | Auto Route Picker INIT |
| `Drive/Mode`, `Drive/Mode request` | `field` / `robot`, and the laptop's request | BioBuzzRobot |
| `Drive/Reset heading` | the **Drive mode** card's button: same as holding View. Refused while the robot drives itself | BioBuzzRobot |
| `Field/Shot` | shooting line, range band and HIVE keep-out while auto-score plans | BioBuzzRobot |
| `Gate and shovel/State` | commanded angles of the two arms, drawn on the **Drive** tab | BioBuzzRobot, Auto Route Picker |
| `Drive/<wheel>/power`, `Drive/<wheel>/velocity` | wheel power (-1 to 1) and speed (ticks/s) | TeleOps, both route pickers, path tests |
| `Drive/Command` | what the sticks or a drive assist ask for: forward, left, turn (-1 to 1) | TeleOps |
| `Shooter/TargetTps`, `VelocityTps`, `AtSpeed` | flywheel target and speed (ticks/s) | every OpMode with the flywheel |
| `Shooter/Output`, `Shooter/Current`, `Shooter/AppliedVolts` | flywheel power (-1 to 1), motor current (A, twice a second) and volts | every OpMode with the flywheel |
| `Shooter/Shots` | POLLEN launched since INIT, counted from flywheel dips (an estimate: there is no ball sensor) | every OpMode with the flywheel |
| `Shooter/RangeIn` | ball exit to aim point (in): the shot table's range | Shooter Tuner, BioBuzzRobot |
| `Shooter Tuner/...`, `Shooter/Record row` | sliders, switch and button | Shooter Tuner |
| `Limelight/det/...`, `Limelight/captureAgeMs`, `Limelight/pipeline` | every AprilTag seen (in, forward / left / up from the robot), age of the image, pipeline | OpModes that read the camera |
| `Limelight/...`, `Field/Limelight` | target, tags, latency, camera pose. `rangeIn` is the floor distance to the nearest tag; no number until a tag is seen | OpModes that read the camera |
| `Kinetic/Controls/<OpMode>` | gamepad labels | app start |
| marks `Auto step 3`, `Auto done`, `Shot 2` | labeled ticks on the graphs | Auto Route Picker, flywheel OpModes |

Kinetic itself sends the battery, telemetry, Limelight stream and robot size. **Game piece** cards stay empty: we have no ball sensor.

## Team layout

The layout ships in the app (`TeamCode/src/main/assets/kinetic/layout.json`).
**Get it on a laptop:** connect, **File**, **Download from robot…** (Ctrl+D), **Full reload**. Repeat after a new APK changes the layout.

| Tab | Opens with | Main card |
|---|---|---|
| **Pit** | no OpMode | Robot status |
| **Route** | Auto Route Picker, INIT | Field with the picked route |
| **Auto** | Auto Route Picker, PLAY | Field with the route and a trail |
| **TeleOp** | a TeleOp | Field, Range, Drive mode |
| **Flywheel** | Shooter Tuner | Flywheel tuner |
| **Shot table** | by hand | Shot table |
| **Vision** | Limelight Diagnostic | Limelight stream |
| **Drive** | Pedro Pose Live, Pinpoint Live, path tests | Field with a trail |
| **Health** | 00 Robot Check | Hubs |
| **Testing** | other test OpModes | Driver Station lines |

To change it: edit in Kinetic, **File**, **Save a copy as a file…**, copy that file over `layout.json`. `KineticLayoutTest` checks the 16 x 9 grid, the 4 card sizes and the topics.

## Tunables

The **Tunables** page lists only the values we tune on the field (at most 90). Every other setting is a fixed number in `config/`: change it in the code and deploy.
To make a value live, take `final` off it and give it a `@KineticTunable` line with units and a range.

| Group | What to tune there |
|---|---|
| `Shooter` | shot table, flywheel PIDF, at-speed window, feeder powers, volley end |
| `Gate`, `Shovel` | servo angles and times, FLOWER collect distances, wiggles and powers |
| `Vision` | where the camera is and its distance scale |
| `CameraServo`, `Driving` | aim and drive gains, slow mode |
| `Auto`, `Checker`, `Run` | plan speeds and times, shooting distance, time margin |
| `AutoShoot`, `Positioning` | shooting cone, settle time, pre-spin, arc |

* Kinetic refuses a value outside its range, so a single live value can never stop an OpMode at INIT. A rule **between two** settings still can: the INIT message names both.
* Values with a lock are read only at INIT. Change them between OpModes. "BioBuzzRobot" also reads the aim and shooting values (`CameraServo`, `AutoShoot`, `Shooter.SHOT_DIP_FRAC`) once, at PLAY: a change works from the next PLAY.
* Values under `Auto`, `Checker`, `Gate.OPEN_SEC` and the `Shovel.COLLECT_*` numbers change the planned auto times: redraw the routes (`tools/render-autos.sh`).
* `Shovel.VERSION` must match the shovel on the robot (`CURRENT` or `V2`). With `V2` the fixed `V2_*` numbers in the code are used.

**Save on robot** keeps values on the robot. They apply at every start, **even in competition mode**, until reverted. Keep the code the truth:

1. **Snapshot…** lists every robot value that differs from the code.
2. **Write to code…**: check each before/after, then write.
3. [Build and deploy](../README.md#build-and-deploy), commit.
4. **Revert all**. Filter **Saved on robot**: it must be empty.

## Flywheel control

`Shooter.FLYWHEEL_KINETIC` (on since 2026-12-28): Kinetic holds the flywheel speed and corrects for the battery voltage. It uses our four
`FLYWHEEL_PIDF` gains, turned into volts. Off: the hub's own speed control, as before; INIT again after changing it.

**Not measured yet** (we counted with these):
* The battery voltage when the gains were tuned: `FLYWHEEL_GAINS_AT_VOLTS` = 12 V.
* The volts that only overcome friction (kS): 0. "Kinetic Mechanism Tuning" can measure it.

The flywheel may settle a little faster or slower than with the hub's control, so check the shots at 39 in before a match (K17).

## Flywheel PIDF

1. Robot on blocks. "Shooter Tuner", PLAY, press **A** (flywheel on).
2. **Flywheel** tab, **Flywheel tuner**: change one of the 4 `FLYWHEEL_PIDF` gains at a time and watch the spin-up. A new gain works on the next loop.
3. Good gains: **Save on robot**, then **Write to code** at the end of the day ([Tunables](#tunables)).

## Shot table with the Shooter Tuner

Only when you redo the shot table (`Shooter.SHOT_TABLE`, rows `{range in, speed ticks/s}`).

1. "Shooter Tuner", PLAY, press **A**. Set the range to the tape number (D-pad left / right, or the **Range (in)** slider).
2. Find the lowest speed that scores (D-pad up / down, or the **Speed (tps)** slider).
3. **Shot table** tab: **Record row** (flywheel on). Same as **Y** on the gamepad.
4. STOP (the table is locked while an OpMode runs), **Send live**, then INIT again. At the end of the day **Save on robot** and **Write to code**.

## Mechanism Tuning

"Kinetic Mechanism Tuning" is run by the **Mechanisms** page. It can measure the flywheel without changing our code.
**Never press Save to make a Kinetic flywheel class.** Our `Launcher` already controls that motor ([Flywheel control](#flywheel-control)), and two controls must never run on one motor.

## Kinetic Drive Tuning

"Kinetic Drive Tuning" is run by the **Drive Tuning** page. Our drive numbers are in `pedro/Constants.java`, measured with Pedro's own tuners.

1. First: "00 Robot Check" shows 0 FAIL, and "Pedro Pose Live" shows the right signs (forward: x up; left: y up; turn left: heading up).
2. Run **Measure only** and compare with `pedro/Constants.java`. Do not replace the Pinpoint pod offsets without comparing.
3. Commit before you apply anything. Then run both "Pedro Path Test" OpModes. Worse? Go back to the commit.
4. Charged battery (12.0 V), clear floor, one person at **STOP**.

## Auto Builder

"Kinetic Auto Routes" runs the 12 routes from the files in `TeamCode/src/main/assets/kinetic`, which you edit on Kinetic's **Auto Builder** page. "Auto Route Picker" still runs the Java routes. A Java route is removed only after its Kinetic version has passed on the robot.
It has one more: **route 13**, `SHORT: SHOOT 4, SIDE FLOWER, SHOOT 4, PARK`. That is route 1 without the rear FLOWER: the same AUTO points, a planned end at 23.1 s instead of 30.3 s, but no 4 POLLEN for TELEOP. As with route 1, a partner stays out of our LOADING ZONE until we have parked. The robot decides which one stays (box **D24** in [`ROBOT-DAY.md`](ROBOT-DAY.md)).

- **Names:** `R04 ...` is route 4, `R01S ...` is route 13. `... other park` parks at the corner end. `R05 no tip` holds the steps for when no tip was seen.
- **Draw for RED.** The robot turns the paths for BLUE. Edits count from the next INIT.
- **Speeds** are in each path's constraints. The robot also slows by itself where mecanum wheels cannot go that fast (sideways, diagonal, turning).
- **Named commands** work where the path before them ends and use the live tunables (shovel, intake, shooting):

| Command | What it does |
| --- | --- |
| `shoot 4`, `shoot 4 REAR`, `shoot 2 by 12.1` | aim with the camera and shoot; a fixed cell; stop at a time (s) |
| `collect side FLOWER`, `collect rear FLOWER`, `collect GARDEN` | pick up |
| `wait for tip` | wait for the partner's tip; the latest safe time is worked out from the paths |
| `wait for tip 9.6`, `wait until 14.5` | the same with a fixed time (s) |
| `only in the full plan`, `not without a tip` | first step of a group: skip the group after a late tip, or with no tip |
| `without a tip run R05 no tip` | run that auto's steps only when no tip was seen |
| `park` | the end |

- **Markers on a path:** `spin up`, `intake on`, `intake off`.
- Use only paths, waits, named commands and sequential groups. INIT shows `FILE ...` for an auto it cannot read.
- After moving a **shooting pose**, test the shot again.
- After an edit run the tests: `KineticDriveSimTest` drives every route in simulation.
- `tools/write-auto-files.sh --force` writes all files again from the Java routes. **Edits made in Kinetic are lost.**

First run on the robot, wheels off the ground, then on the field at an empty spot:

- [ ] **B1** INIT "Kinetic Auto Routes". You should see `KINETIC DRIVES` and no `FILE` line. Press D-pad left (RED): after the robot was switched on, PLAY is refused until you choose. The log says how long reading took: ____ ms.
- [ ] **B2** On blocks, route 6, PLAY: the robot wants to slide to its right. Tops of the front left and back right wheels move toward the front, front right and back left toward the back. **STOP** once you have seen all four, or at once if one is wrong. `PROBLEM` lines are normal: the robot does not move.
- [ ] **B3** On the field, route 6. It parks in the zone. Off by ____ in.
- [ ] **B4** Tune `Auto/Controller` on the dashboard: shaking = lower **kP**; stops short = raise **kStatic**; slides past = lower the paths' slowing-down limit. Copy the values into `kinetic.project.json`.
- [ ] **B5** Route 1, then the others. Compare each with its Java route: time, poses, HIVE and FLOWER clearance.

## Hubs card

**Hardware** page, **Hubs**: volts, current, temperature, firmware and warnings of both hubs.

* Reading the hubs costs loop time: leave the page when you are done.
* Firmware **!** mark: a mentor updates the hubs with REV Hardware Client.
* The status bar **fault chip** only shows things: Kinetic never stops our OpModes.

## Printed controller sheet

1. INIT "BioBuzzRobot".
2. **Controllers** page, **Source**: **Robot**, **Labels**: **The running OpMode**.
3. **Export PNG** (Theme **Print**, **Both side by side**, **Binding table** on).

The words of this sheet ("BioBuzzRobot") are in `logic/booklet/ControllerBindings.java`; `ControlLabels.java` sends them. Change them and [`CONTROLS.md`](CONTROLS.md) together.

## Logs

**Logs & Recordings**, **Robot log**. To review a match: in the pit, USB cable to the Control Hub, source **USB: device files**, open the match log in `FIRST/matchlogs`.
**Vision** page: look only. **Never press Switch**: our code needs pipeline 0.

## Checklists on the Test Day page

**Test Day** turns a Markdown file with `- [ ]` boxes into a checklist. Click **Open…** and pick:

* [`docs/AUTOS.md`](AUTOS.md#new-auto-test-checklist): the new-auto test checklist;
* [`docs/ROBOT-DAY.md`](ROBOT-DAY.md): the first day back at the robot;
* this file: [Kinetic checks to do later](#kinetic-checks-to-do-later);
* [`README.md`](../README.md#before-an-event): the steps before an event.

Do not press **Create a starter checklist**: Test Day would open that generic file every time.

## Competition mode

Only the Driver Station may be on the robot's Wi-Fi during a match (R704). Gamepads must be cabled (R904).

* Run "Kinetic Competition Mode" before an event ([steps](../README.md#before-an-event)). While the link is on, the INIT screens show `Kinetic link ON: run Competition Mode`.
* An INIT line `Built with uncommitted changes (main@...)` means the app holds code that is not in git. It does not stop the OpMode. Commit, then install again.
* Values **saved on the robot** still apply in competition mode: write them to code first.

## After a Kinetic update

`KineticVersionTest` fails on purpose when the library copy changes. Then:

1. Read Kinetic's changelog. Update only with the app (**Settings**, **About**, **Robot library**), never on a match day.
2. Build with JDK 17 ([Build and deploy](../README.md#build-and-deploy)) and run `./gradlew :TeamCode:testDebugUnitTest`. Only `KineticVersionTest` may fail.
3. If the library now sends a topic ours sends too, use the library's. Check that competition mode still turns every call off.
4. INIT "BioBuzzRobot", "Auto Route Picker" and "Manual TeleOp": no new warning.
5. Change `DashboardSetup.CHECKED_KINETIC_VERSION` and the version at the top of this file. Run the tests again. Commit.

## Kinetic checks to do later

Not yet checked on our robot with 1.9.40. Robot on blocks, one person at **STOP**, no POLLEN unless a box says so.

- [ ] **K1** Download the layout ([Team layout](#team-layout)). You should see 10 tabs and live telemetry.
- [ ] **K2** **Tunables** page: at most 90 values, each with a unit or a description. **Saved on robot** is empty.
- [ ] **K3** "Manual TeleOp", PLAY, move the left stick: **Wheels** (Drive tab) follows the stick. Loop time ____ ms.
- [ ] **K4** "Shooter Tuner", PLAY, press **A**: the **Flywheel tuner** shows target, speed and 4 gains.
- [ ] **K5** **Shot table** tab, **Record row**: the row shows on the laptop and the Driver Station. Then **Revert**.
- [ ] **K6** Feed 3 POLLEN one at a time (nobody behind the robot): `Shooter/Shots` goes 1, 2, 3, with a mark on each speed dip.
- [ ] **K7** "Auto Route Picker", INIT, press D-pad left or right once: change the route and the alliance on the laptop, then on the gamepad. Both follow; the Field card draws the route.
- [ ] **K8** PLAY a short route: marks `Auto step 1`, `Auto step 2` ... `Auto done` on the recording, in order.
- [ ] **K9** "BioBuzzRobot", PLAY: press Menu, then the **Drive mode** card. The card follows Menu, the robot follows the card. The next run starts robot-centric. In field-centric click **Reset heading**: two blips, and stick up is the robot's front now.
- [ ] **K10** Hold RT with the camera on the UP cell: the **Field** card draws the shooting line; the **Drive** tab shows the gate and shovel move.
- [ ] **K11** **Controllers** page: labels **From robot**, the same as [`CONTROLS.md`](CONTROLS.md).
- [ ] **K12** **Hardware** page: both hubs within 0.5 V of the battery, no **!** mark; Pinpoint on I2C bus 3; the Limelight listed.
- [ ] **K13** **Vision** page: temperature ____ °C, fps ____, pipeline 0.
- [ ] **K14** INIT each main OpMode: its tab opens by itself and no card is empty, cut off or needs scrolling at 1366 x 768. Exceptions ____ .
- [ ] **K15** Optional: **3D Field**, **Import CAD**, a point named `Camera` on the lens, **Align and save**. Then `Robot3dCameraTest` runs and passes (lens within 0.5 in).
- [ ] **K16** Gamepads (new in 1.9.17), "BioBuzzRobot": the Driver Station gamepad drives, rumbles and shows the alliance light, with competition mode off and on. Laptop gamepad:
  - [ ] Hold a stick and turn off the laptop's Wi-Fi: the wheels stop.
  - [ ] Turn the Wi-Fi back on with the stick still held: the wheels stay stopped until you let go of everything once.
  - [ ] Hold a laptop button and move the Driver Station stick: the Driver Station takes over at once. Let go of that stick: after 0.3 s the laptop drives again, but the held button does nothing until you release it.
  - [ ] Turn on a second laptop's gamepad with the same number: it is refused with a message.
  - [ ] Hold a laptop stick while pressing INIT, then again while pressing START: it reads as centered for the first 0.5 s.
- [ ] **K17** Kinetic flywheel control. On blocks, "Shooter Tuner": first set 500 ticks/s, **A**: it holds a steady speed. Then 1125 ticks/s: it spins up, holds a steady speed and brakes on **A**. Then **X** stops it too. Do the same with `Shooter.FLYWHEEL_KINETIC` off (INIT again) and compare the speed. On the field: shots from 39 in still score. If not: `Shooter.FLYWHEEL_KINETIC` off, INIT again.
- [ ] **K18** Kinetic position filter. First "Limelight Diagnostic": the distance to a tag matches the tape. Then "BioBuzzRobot": drive around, stop in front of the tags: the robot on the **Field** card stands where it really is and does not jump. RT still aims and scores. If not: `Positioning.POSE_FILTER` = CURRENT, INIT again.
- [ ] **K19** Path tests (full power). First the lost-link stop, on blocks with "Shooter Tuner" (same guard): 500 ticks/s, **A**, turn off the Driver Station's Wi-Fi: the flywheel brakes in about 0.5 s, not 2 s. Then the path tests on the floor, the 48 in path and 5 ft around it clear: hold **A**, let go after about 1 ft: the robot stops at once.
