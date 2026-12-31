# First day back at the robot

One pass, in this order, for code that has only run in simulation (written for the robot code of `c96eeec`, Kinetic 1.9.39). About 1 to 2 hours. RED unless a box says otherwise.
Kinetic's **Test Day** page opens this file as a checklist ([`KINETIC.md`](KINETIC.md#checklists-on-the-test-day-page)).

**You need:** 3 people, 2 charged batteries, blocks, 2 USB gamepads (light next to **MODE** off), a laptop with Kinetic, a tape measure, 4 POLLEN.
D6 also needs a third gamepad and a second laptop with Kinetic. D11 needs a loose HIVE tag. From D17 on: the field with its walls, the LOADING ZONE and the HIVE with its tags. D25 needs a second robot or a long padded pole.

> **Person 1** holds the Driver Station and does nothing else (only D14 adds one step). **Person 2** has the gamepad and the laptop. **Person 3**, robot on blocks: stands at its power switch. Robot on the floor: stands outside the field like everyone else, and goes to the switch only when the robot stands still.
> **STOP on the Driver Station is the only STOP you trust.** STOP in Kinetic can vanish or do nothing when the connection drops.
> **Robot on the floor:** stop it from where you stand, with STOP on the Driver Station. Never walk up to a moving robot. If the link drops, the robot stops every OpMode by itself after about 2 s: stay away until it stands still.
> **Robot on blocks:** if STOP does not work or the link is off, the power switch on the robot is the STOP.

**If a box fails:** press STOP, write down the box and the exact words on the screen, and do what the box says. Do not go on to the next part until every box of this part passes.

## 1. On blocks: STOP and the gamepad

All 4 wheels off the floor, no POLLEN inside, hands and hair away. The gate arm and the shovel move at INIT.

- [ ] **D1** Update Kinetic on the laptop to 1.9.39, get the current `main` and install it ([Build and deploy](../README.md#build-and-deploy)). Then check which version is on the robot: Kinetic **Code & Deploy**, card **Project**, tab **Robot**. **Must happen:** it says `The robot runs your current commit` with nothing about uncommitted changes, and the Driver Station lists "Kinetic Auto Routes". Commit on the robot: ____. **If not:** another USB cable, install again. Do not start with another version: this list does not fit it.
- [ ] **D2** INIT "Manual TeleOp", gamepad **Menu and A**. **Must happen:** `Ready: press PLAY`, no `NO GATE SERVO`, no `NO SHOVEL SERVO`, no `IMU FAILED`. **If not:** check that cable and the active configuration `Competition`.
- [ ] **D3** PLAY. Hold the left stick a little forward, then press **STOP** on the Driver Station with the stick still held. **Must happen:** the wheels turn, then stop at once. **If not:** power off. Nobody drives this robot until it is fixed.
- [ ] **D4** INIT and PLAY again. Stick forward, stick right, turn right, then let go each time. **Must happen:** forward: the top of every wheel moves toward the intake. Letting go stops the wheels. **If not:** Logitech **MODE** light off; else do D8 and look at its wheel step.
- [ ] **D5** Kinetic, connected: pick "Manual TeleOp", **INIT**, **START**, then **STOP**, all from the laptop. **Must happen:** the Driver Station follows each click. **If not:** use only the Driver Station today and write down which click failed. If Kinetic does not connect, run "Kinetic Competition Mode" and press PLAY until it says `Competition mode flag removed.`
- [ ] **D6** Cover the camera and keep everyone away from the back: if the camera sees the UP cell, the flywheel spins up by itself, and it is not tested yet. Laptop gamepad: do the 5 boxes under **K16** in [`KINETIC.md`](KINETIC.md#kinetic-checks-to-do-later). **Must happen:** the wheels stop when the laptop's Wi-Fi goes off and stay stopped until you let go of everything. **If not:** do not use the laptop gamepad.

## 2. Sensors and every part at low power

"00 Robot Check" leads you through 12 steps. **A** = yes / start, **B** = no (stops the motor), **Y** = skip, **X** = again. Read the screen before each **A**.

- [ ] **D7** Steps 1 and 2. **Must happen:** battery 12.4 V or more, every device name found. **If not:** change the battery; fix the name or cable it shows.
- [ ] **D8** Step 3, wheels, one at a time. **Must happen:** the wheel it names turns, top toward the front. **If not:** **B**. Wrong wheel: motor cables swapped. Encoder silent: that motor's encoder cable.
- [ ] **D9** Step 4, robot on the **floor**: push it 12 in forward, then turn it 90 deg counter-clockwise by hand. **Must happen:** PASS. **If not:** check the pod cables (forward = X port, sideways = Y port). Then back on the blocks.
- [ ] **D10** Steps 5 to 9: intake, flywheel, feeder, gate arm, shovel. Hands away while anything moves: the shovel swings out over the front. It then stays out for 2 s: push its front edge once with a stick, not with a hand. **Must happen:** each one PASS, and the shovel does not flop. **If not:** **B**, then [Troubleshooting](../README.md#troubleshooting).
- [ ] **D11** Uncover the camera. Steps 10 to 12: hold a HIVE tag behind the robot at arm's length, press every button once, read the summary. **Must happen:** 0 FAIL, nothing skipped. **If not:** fix the FAIL lines and run it again. Do not start part 3.

## 3. On blocks: the flywheel at working speed

Nobody behind the robot. These boxes test the new Kinetic flywheel control for the first time.

- [ ] **D12** "Shooter Tuner", PLAY. **LB** + **D-pad down**, then **D-pad down** alone, until the target is about 500. Press **A**, wait 5 s, press **A**. **Must happen:** it holds a steady speed near 500, then brakes. **If not:** **X**, STOP, and do the "If not" of D13.
- [ ] **D13** Target 1125, **A**. When it is steady, press **X**. Speed held: ____ ticks/s. **Must happen:** `READY` shows, the speed stays steady, **X** brakes it. **If not:** Kinetic **Tunables**: `Shooter.FLYWHEEL_KINETIC` off, **Save on robot**, INIT again, repeat D12. Then the old control is back: tell the programmer. Without **Save on robot** the new control returns at the next restart. Look at the value again after each battery change.
- [ ] **D14** Lost link. Person 3 has a hand at the power switch. Person 2: target about 500, **A**. Person 1 then turns off the Driver Station's Wi-Fi in the panel you pull down from the top: do not leave the Driver Station app. Turn the Wi-Fi on again and open the match log. **Must happen:** the flywheel brakes in about 0.5 s, **not 2 s** (after 2 s the robot stops every OpMode anyway), and the log says `Stopped: the Driver Station link was lost.` **If not:** power off if it still turns, and do **not** do D21 to D23.
- [ ] **D15** "BioBuzzRobot", PLAY. Hold **RB**, then **A**. Then hold **D-pad up** and let go. **Must happen:** roller in, roller out; flywheel up, gate opens, then it brakes and the gate closes. **If not:** STOP, repeat that step of "00 Robot Check". The flywheel can also spin by itself when the camera sees the UP cell: that is the pre-spin.
- [ ] **D16** "Kinetic Auto Routes", still on blocks: boxes **B1** and **B2** in [`KINETIC.md`](KINETIC.md#auto-builder) (route 6). The robot wants to slide to its right, so the wheels do **not** all turn the same way. Press STOP once you have seen all 4. **Must happen:** `KINETIC DRIVES`, no `FILE` line. Front left and back right: the top of the wheel moves toward the front. Front right and back left: toward the back. (These directions are calculated from the code; this box is their first check on the real robot.) Normal on blocks: the wheels stop after about 2.4 s and start again, and `PROBLEM` lines show, because the robot does not move. **If not:** STOP. Do not run "Kinetic Auto Routes" on the floor: tell the programmer.

## 4. On the floor: slow, then a short path

Clear the floor. Only the robot inside the space the box names.

- [ ] **D17** Camera: do the [camera check](../README.md#camera-check) at the C1 start. dx ____ in, dy ____ in. **Must happen:** both within about 1 in, and the range matches the tape within about 1 in. **If not:** do not use RT, LT, park assist or an auto that waits for a tip. Tell the programmer the two numbers.
- [ ] **D18** "BioBuzzRobot", D-pad left (RED) in INIT, PLAY. Hold **LB** (slow) and drive forward, right, and turn. **Must happen:** the robot goes where the stick points. **If not:** STOP, then D4 again.
- [ ] **D19** Still slow, stop at 3 places in view of the HIVE tags. Compare the robot on Kinetic's **Field** card with the floor. Largest error ____ in. **Must happen:** `Position` shows numbers, the picture is where the robot is, and it does not jump. **If not:** `Positioning.POSE_FILTER` to CURRENT, **Save on robot**, INIT again, repeat. Look at the value again after each battery change.
**If the robot drives to a wrong place** while you hold RT, LT or D-pad down (park assist): let go at once and drive by hand in robot-centric (press **Menu** if the `Sticks` line says `FIELD`). Then STOP and INIT.

- [ ] **D20** Back of the robot toward the UP cell, about 39 in away, 4 POLLEN. **The robot now drives by itself** to the closest spot in front of the cell. Everyone clear of the robot and of the HIVE: the shots can tip it. Hold **RT**. In the cell: ____ of 4. **Must happen:** it drives there, stands still, aims, then shoots; letting go stops it at once. **If not:** let go, read the `Waiting:` or `Stopped:` line in [the table](../README.md#waiting-and-stopped). Shots short or high: write down the flywheel speed.
- [ ] **D21** "Pedro Path Test: Forward". **This is not slow: it uses full path speed.** The 48 in ahead and 5 ft around it clear. INIT, PLAY, hold **A**, let go after about 1 ft. **Must happen:** it stops as soon as you let go. **If not:** STOP. No autos today.
- [ ] **D22** INIT again, PLAY, hold **A** for the whole run. Then the same with "Pedro Path Test: Strafe" (it goes to the robot's right). End error: ____ in and ____ in. **Must happen:** each ends within about 2 in of its start. **If not:** D9 again, then the Pedro tuners ([After a change to the robot](../README.md#after-a-change-to-the-robot)).
- [ ] **D23** Before each of the two runs do the boxes **A0.1** to **A0.4** in [`AUTOS.md`](AUTOS.md#new-auto-test-checklist), after it **A0.5** and **A0.6**. First "Auto Route Picker", route **6**, `RIGHT`: box **A1**. Then the same in "Kinetic Auto Routes" (box **B3** in [`KINETIC.md`](KINETIC.md#auto-builder)). **Must happen:** both park, no wall contact, no `PROBLEM`. **If not:** the "Auto Route Picker" run fails: stop here, no autos today, not in "Kinetic Auto Routes" either. Only the Kinetic one fails: use "Auto Route Picker" and send the match log.

**All 23 boxes pass:** the robot is ready for practice.

## 5. Next, when there is time

**Don't let your partner park in the LOADING ZONE before we have parked, except with the routes and limits in [this table](AUTOS.md#park-side). TEAM ROUTES: do what your team's page in the booklet says.** Our robot drives through the zone.

- [ ] **D24** The longer routes: [`AUTOS.md`](AUTOS.md#new-auto-test-checklist) from **A2** on (if A2 fails, no route that drives), first in "Auto Route Picker", then in "Kinetic Auto Routes". Route 7 (box A12): a cardboard box stands in for the parked partner robot. By plan we pass it 3 in away and a move may be 1.5 in off. No real robot there before box D27 is done. Kinetic route 1 took ____ s (not the "Auto Route Picker" route 1, which ends at about 29 s). Do not count on its PARK points before this was timed here. **Must happen:** it parks before 30 s (planned 30.3 s, 28.5 s in simulation). **If not:** use the "Auto Route Picker" version of route 1 in matches.
- [ ] **D25** Blocked robot, only after route 1 passed. While it drives to the side-wall FLOWER, hold it with another robot or a long padded pole, **never with hands or feet**, until the step on the screen changes: about 7 s. Let go to the side and stay out of its way: it drives on by itself. Slowest loop: ____ ms (`Robot/LoopMsMax`). **Must happen:** the match log says `off the plan: stopped to look for a clear way`, and the robot goes on without touching the HIVE, a FLOWER plate or a wall. It may not finish the route. Let go earlier, it drives on at once: that is correct, but it does not test the search. **If not:** STOP, and send the match log.
- [ ] **D26** The other Kinetic boxes: K1 to K15 in [`KINETIC.md`](KINETIC.md#kinetic-checks-to-do-later). Of K17 only the comparison with `Shooter.FLYWHEEL_KINETIC` off is left. D17, D19 and D20 cover K18; D14 and D21 cover K19.
- [ ] **D27** How far off the robot really ends (never measured yet). Start with route 7 and its cardboard box (A12), then each route you want to use in matches, RED: **5 runs each** from the same start tile. When the route has ended, press **STOP** on the Driver Station and wait until the robot stands still: until then its wheels hold it in place with power. Then go in and, before anyone moves the robot, put tape on the floor at its two corners nearest the walls, and measure from its outermost edge to both walls. Plan: red wall **2.0 in** on every route. Rear wall: park RIGHT and routes 8 and 12 **40.3 in**, park LEFT **12.6 in**, route 7 **12.3 in**, route 9 **43.3 in**. Largest difference from the plan: route 7 ____ in, route ____ : ____ in, route ____ : ____ in. Smallest gap to the box on route 7: ____ in. Did it touch the box? ____ . **Must happen:** no difference over 1.5 in, and it never touched the box. **If not:** do not use that route next to a parked robot, and send the numbers and match logs. **Route 7 next to a parked Coastside** needs more than this box: Coastside's yes to the 14.3 in, a smallest gap to the box of at least 1 in on all 5 runs (plan 3 in), and the programmer's decision. What the numbers are for: a robot parked next to our end spot needs a gap larger than the largest difference, with 1 in to spare. For driving past a parked robot, the smallest gap to the box counts, not the difference at the end.

**At the end:** send the programmer this list with every number, the failed boxes, and the match logs (`FIRST/matchlogs` on the Control Hub).
