# First day back at the robot

One pass, in this order, for code that has only run in simulation (written for `4b7669d`, Kinetic 1.9.39). About 1 to 2 hours. RED unless a box says otherwise.
Kinetic's **Test Day** page opens this file as a checklist ([`KINETIC.md`](KINETIC.md#checklists-on-the-test-day-page)).

**You need:** 2 people, 2 charged batteries, blocks, a USB gamepad (light next to **MODE** off), a laptop with Kinetic, a tape measure, 4 POLLEN, a HIVE with its tags.

> **One person holds the Driver Station and does nothing else. STOP on the Driver Station is the only STOP you trust.** STOP in Kinetic can vanish or do nothing when the connection drops.
> When the Driver Station link itself is off, the power switch on the robot is the STOP: know where it is.

**If a box fails:** press STOP, write down the box and the exact words on the screen, and do what the box says. Do not go on to the next part until every box of this part passes.

## 1. On blocks: STOP and the gamepad

All 4 wheels off the floor, no POLLEN inside, hands and hair away. The gate arm and the shovel move at INIT.

- [ ] **D1** Install the current `main` ([Build and deploy](../README.md#build-and-deploy)) and update Kinetic on the laptop to 1.9.39. **Must happen:** `Success`, and the Driver Station lists "Kinetic Auto Routes". **If not:** another USB cable, install again.
- [ ] **D2** INIT "Manual TeleOp", gamepad **Menu and A**. **Must happen:** `Ready: press PLAY`, no `NO GATE SERVO`, no `NO SHOVEL SERVO`, no `IMU FAILED`. **If not:** check that cable and the active configuration `Competition`.
- [ ] **D3** PLAY. Hold the left stick a little forward, then press **STOP** on the Driver Station with the stick still held. **Must happen:** the wheels turn, then stop at once. **If not:** power off. Nobody drives this robot until it is fixed.
- [ ] **D4** PLAY again. Stick forward, stick right, turn right, then let go each time. **Must happen:** forward: the top of every wheel moves toward the intake. Letting go stops the wheels. **If not:** Logitech **MODE** light off; else do D8 and look at its wheel step.
- [ ] **D5** Kinetic, connected: pick "Manual TeleOp", **INIT**, **START**, then **STOP**, all from the laptop. **Must happen:** the Driver Station follows each click. **If not:** use only the Driver Station today and write down which click failed. If Kinetic does not connect, run "Kinetic Competition Mode" and press PLAY until it says `Competition mode flag removed.`
- [ ] **D6** Laptop gamepad: do the 5 boxes under **K16** in [`KINETIC.md`](KINETIC.md#kinetic-checks-to-do-later). **Must happen:** the wheels stop when the laptop's Wi-Fi goes off and stay stopped until you let go of everything. **If not:** do not use the laptop gamepad.

## 2. Sensors and every part at low power

"00 Robot Check" leads you through 12 steps. **A** = yes / start, **B** = no (stops the motor), **Y** = skip, **X** = again. Read the screen before each **A**.

- [ ] **D7** Steps 1 and 2. **Must happen:** battery 12.4 V or more, every device name found. **If not:** change the battery; fix the name or cable it shows.
- [ ] **D8** Step 3, wheels, one at a time. **Must happen:** the wheel it names turns, top toward the front. **If not:** **B**. Wrong wheel: motor cables swapped. Encoder silent: that motor's encoder cable.
- [ ] **D9** Step 4, robot on the **floor**: push it 12 in forward, then turn it 90 deg counter-clockwise by hand. **Must happen:** PASS. **If not:** check the pod cables (forward = X port, sideways = Y port). Then back on the blocks.
- [ ] **D10** Steps 5 to 9: intake, flywheel, feeder, gate arm, shovel. Keep fingers away: the shovel swings out over the front. **Must happen:** each one PASS. **If not:** **B**, then [Troubleshooting](../README.md#troubleshooting).
- [ ] **D11** Steps 10 to 12: hold a HIVE tag behind the robot at arm's length, press every button once, read the summary. **Must happen:** 0 FAIL, nothing skipped. **If not:** fix the FAIL lines and run it again. Do not start part 3.

## 3. On blocks: the flywheel at working speed

Nobody behind the robot. These boxes test the new Kinetic flywheel control for the first time.

- [ ] **D12** "Shooter Tuner", PLAY. **LB** + **D-pad down**, then **D-pad down** alone, until the target is about 500. Press **A**, wait 5 s, press **A**. **Must happen:** it holds a steady speed near 500, then brakes. **If not:** **X**, STOP, and do the "If not" of D13.
- [ ] **D13** Target 1125, **A**. When it is steady, press **X**. Speed held: ____ ticks/s. **Must happen:** `READY` shows, the speed stays steady, **X** brakes it. **If not:** Kinetic **Tunables**: `Shooter.FLYWHEEL_KINETIC` off, INIT again, repeat D12. Then the old control is back: tell the programmer.
- [ ] **D14** Lost link. Target about 500, **A**, then turn off the Driver Station's Wi-Fi. A second person stands at the robot's power switch. **Must happen:** the flywheel brakes in about 0.5 s. **If not:** power off, and do **not** do D20 to D22.
- [ ] **D15** "BioBuzzRobot", PLAY. Hold **RB**, then **A**. Then hold **D-pad up** and let go. **Must happen:** roller in, roller out; flywheel up, gate opens, then it brakes and the gate closes. **If not:** STOP, repeat that step of "00 Robot Check". The flywheel can also spin by itself when the camera sees the UP cell: that is the pre-spin.

## 4. On the floor: slow, then a short path

Clear the floor. Only the robot inside the space the box names.

- [ ] **D16** Camera: do the [camera check](../README.md#camera-check) at the C1 start. dx ____ in, dy ____ in. **Must happen:** both within about 1 in, and the range matches the tape within about 1 in. **If not:** do not use RT, LT, park assist or an auto that waits for a tip. Tell the programmer the two numbers.
- [ ] **D17** "BioBuzzRobot", D-pad left (RED) in INIT, PLAY. Hold **LB** (slow) and drive forward, right, and turn. **Must happen:** the robot goes where the stick points. **If not:** STOP, then D4 again.
- [ ] **D18** Still slow, stop at 3 places in view of the HIVE tags. Compare the robot on Kinetic's **Field** card with the floor. Largest error ____ in. **Must happen:** `Position` shows numbers, the picture is where the robot is, and it does not jump. **If not:** `Positioning.POSE_FILTER` to CURRENT, INIT again, repeat.
- [ ] **D19** Back of the robot toward the UP cell, about 39 in away, 4 POLLEN. Hold **RT**. In the cell: ____ of 4. **Must happen:** it stops, aims, then shoots; letting go stops it at once. **If not:** let go, read the `Waiting:` or `Stopped:` line in [the table](../README.md#waiting-and-stopped). Shots short or high: write down the flywheel speed.
- [ ] **D20** "Pedro Path Test: Forward". **This is not slow: it uses full path speed.** The 48 in ahead and 5 ft around it clear. Hold **A**, let go after about 1 ft. **Must happen:** it stops as soon as you let go. **If not:** STOP. No autos today.
- [ ] **D21** INIT again, hold **A** for the whole run. Then the same with "Pedro Path Test: Strafe" (it goes to the robot's right). End error: ____ in and ____ in. **Must happen:** each ends within about 2 in of its start. **If not:** D9 again, then the Pedro tuners ([After a change to the robot](../README.md#after-a-change-to-the-robot)).
- [ ] **D22** "Auto Route Picker", route **6**, `RIGHT`: box **A1** in [`AUTOS.md`](AUTOS.md#new-auto-test-checklist). Then the same route in "Kinetic Auto Routes". **Must happen:** both park, no wall contact, no `PROBLEM`. **If not:** the Kinetic one alone fails: use "Auto Route Picker" and send the match log. Both fail: no autos today.

**All 22 boxes pass:** the robot is ready for practice.

## 5. Next, when there is time

- [ ] **D23** The longer routes: [`AUTOS.md`](AUTOS.md#new-auto-test-checklist) from A3 on, first in "Auto Route Picker", then in "Kinetic Auto Routes". Kinetic route 1 took ____ s. **Must happen:** it parks before 30 s (planned 30.3 s, 28.5 s in simulation). **If not:** use the "Auto Route Picker" version of route 1 in matches.
- [ ] **D24** Blocked robot, only after route 1 passed. While it drives to the side-wall FLOWER, hold it up for about 3 s with another robot or a long padded pole, **never with hands or feet**. Slowest loop: ____ ms (`Robot/LoopMsMax`). **Must happen:** when free, it stops for a moment and goes on without touching the HIVE, a FLOWER plate or a wall. **If not:** STOP, and send the match log (look for `off the plan`).
- [ ] **D25** The other Kinetic boxes: K1 to K15 in [`KINETIC.md`](KINETIC.md#kinetic-checks-to-do-later). D12 to D14 and D20 cover K17 and K19 except the shots at 39 in, which D19 covers.

**At the end:** send the programmer this list with every number, the failed boxes, and the match logs (`FIRST/matchlogs` on the Control Hub).
