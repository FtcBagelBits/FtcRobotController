# Bob Lab • Team 31452

A local Java 17 simulator for BIOBUZZ pollen practice. Run a two-minute drill, the last 30 seconds, or the robot's own AUTO followed by TeleOp. It runs on the laptop with no Control Hub. It has no deployment path and makes no changes to robot settings. The team-owned code used by this build is on the v88 student cleanup branch.

**Bob Lab 1.6 starts in R, PollenBot.** The footer shows which robot build it was compiled from. Practice the driver sequence with the fixed launcher. A–D are experiments. Make fresh recordings for 1.6. Earlier tapes are rejected because the flywheel now slows with each ball and coasts before it brakes, as it does on the robot.

## Start here

From the checkout root with a JDK 17 or newer, run the command for your laptop. No Gradle sync, Android SDK or Node installation is needed for normal practice.

| System | Test | Start |
|---|---|---|
| macOS or Linux | `bash sim/run.sh test` | `bash sim/run.sh` |
| Windows Command Prompt | `sim\\run.cmd test` | `sim\\run.cmd` |
| Windows PowerShell | `.\\sim\\run.cmd test` | `.\\sim\\run.cmd` |

The scripts compile on every launch, using the laptop's checkout. If a JDK can't be found, set JAVA_HOME to a full JDK or the bundled Android Studio runtime that includes javac. The scripts check common Android Studio paths. Run `java -version` and `javac -version` when troubleshooting. If a browser doesn't open, copy the complete localhost URL printed by Java, including the part after the hash. Keep the terminal open. Quit from the top bar or press Ctrl+C. Each new tab gets an independent field, and Quit ends the server for all its tabs.

## Private V4 and release height

You can drive and review shots with the built-in schematic. For the detailed robot, obtain the private team update ZIP from a mentor and run this in the checkout with Python 3.8+.

```sh
python3 sim/install-cad.py "$HOME/Downloads/Bob-Lab-1.3.zip"
```

On Windows, use `py -3 sim/install-cad.py "$HOME\Downloads\Bob-Lab-1.3.zip"` in PowerShell. Reload the app after installation. The installer verifies one mesh and stores it in your home folder under .bob-lab/assets. Keep CAD, design files, screenshots, transfer packages, raw logs and generated builds outside source control. Do not use an earlier kit that embeds the model in the JAR.

**Tune → Release height** sets the modeled height of the ball center at separation. The 12-inch default is an estimate. Measure it on Bob. Planner, flight, alternate trajectory, comparisons and review share this height. Feed interval means the delay to the first ball or the time since the last release within a continuous feed. It rounds to 20 ms ticks.

## V4 CAD

- Open **V4 CAD** to orbit the robot. Scroll to zoom. Use **Solo** to isolate a layer, **Show all** to restore the assembly and **Separate layers** for an exploded view. The turret preview slider has no effect on the drill.
- Select **3D** or open **Review shots** to see the V4 model. In the inspector, clear **Use V4 in 3D & replay** to return to the schematic. If the browser lacks WebGL 2 the schematic remains available.
- In 2D, select **Overlays → V4 footprint & wall gap**. Mint outlines the lower assembly, gold the rotating upper. A negative gap turns the lower outline red. This compares CAD extents with the four simulated perimeter walls, even if the original 18-inch collision square lets you get closer.
- Geometry is displayed at scale. The model assumes a yaw joint and holds pitch at the exported pose. Hood pitch is fixed in the mesh. The visual turret axis is inferred. The physical camera, flight and collision models still need calibration. Look for bob-lab-1.6 in the footer.

## Choose a start

| Start | What happens |
|---|---|
| **Practice drill** | Two minutes with loose pollen on the field. |
| **Endgame · 4 to 7 in our cell** | 30 seconds left, four aboard and a known count in our UP cell. Each Reset moves Bob and may switch the UP side. The coach reads the [shoot-or-park table](../docs/drive-team/coach-strategy.md) and calls **SHOOT** or **PARK NOW**. Watch **Points if it ended now**. |
| **Match · Primary AUTO** | The robot's own match program drives for 30 seconds from its real start, with default INIT rows. Then you take over for two minutes. |
| **Match · Secondary AUTO** | The same from the other wall. It waits for the partner to tip the hive. Tune sets that time, 5 s to begin with. Set it to 0 and press **T** yourself to be the partner. |

AUTO stops for the handoff call: load, UP side and what SWARM needs. Press Resume when the driver is ready. The run log names every AUTO step. During AUTO you can still cause trouble with T, J, V, H and O. Matches start with the real field: four pollen in each flower and garden. To empty a flower in TeleOp, lower the drainer, drive it in and swing sideways. The number on a flower is what it has left.

## Five-minute practice

1. Select **R** and **You**. Start and let the camera find the hive. Tap **F** or **Circle** once. Watch the chassis turn and the flywheel spin up. The three-second feed starts after the aim and speed checks. The right stick cancels Circle. R1 or L1 takes over the launcher, but Bob still finishes the turn, as the robot does today.
2. Reset and hold **Space** or **R1**. Bob spins up and feeds while you hold the button. Try the difference between releasing early and holding through spin-up. Lower the drainer with **X** or **Cross** to run intake continuously. Raise it before clearing a jam.
3. Choose **Watch a demo** to see the pilot collect pollen and switch ends. Both alliances start flush with their primary wall. Blue rotates the red start by 180°. In 2D use **Overlays → Primary AUTO** for the default shot and park waypoints. These lines show the intended path only. The pilot runs a separate two-minute drill.
4. Pause with **P**. Choose an event, drag the timeline or use comma and period to step by 20 ms. **Latest** returns to the end. Period advances a paused live run by one tick when there is time left. Imported runs are read-only.
5. Practice the end of the match. Watch **Fifth-ball risks**. Bob cannot count balls, so each one is a ball the real intake might have taken with four aboard (G407). At 30 seconds have your coach call SHOOT or PARK NOW. **In loading zone** says Yes once a corner of the chassis is over the tape.
6. Choose **Review shots** and **Go to release frame**. Yellow follows the actual simulated flight. Mint shows a different release position for the same velocity, scatter and timing. A square marks the chassis. Check the suggested position for a drivable approach. The controller may aim differently there. **Save run** stores the full tape, including when you are reviewing an earlier frame.

| R action | Keyboard | Standard PS controller |
|---|---|---|
| Drive relative to Bob | Arrows or W S A D | Left stick |
| Turn | Q E | Right stick X |
| Aim, spin and feed | Tap F | Tap Circle |
| Manual launcher | Hold Space | Hold R1 |
| Reverse launcher with drainer up | Hold L | Hold L1 |
| Intake in / out | Hold I / R | R2 / L2, analog |
| Toggle drainer / raise | X / Z | Cross / Square |
| Trim drainer up / down | = / − | D-pad up / down |
| Add / subtract a driver score mark | M / N | D-pad right / left |
| Pause or resume | P | Options |

Connect a standard-mapped controller by USB in Chrome or Edge. Press a button and center the sticks. Release controls after switching tabs or disconnecting. Use T for a partner tip, J for a jam, V or H to hide all or half the tags, and O for a lost Pinpoint. In R you can still drive and hold R1 without it. Circle needs it back, plus a new look at the hive. Driver marks are independent of simulated deliveries. The 3D camera orbits by dragging and zooms by scrolling. Dragging pauses playback.

## What to trust

Use this for controls, sequencing and software comparisons. The start, launcher offsets and route reference follow TeamCode. Real recordings inform drive response and spin-up. On six held-out recordings, position error averaged **4.79 in RMS at one second and 46.01 in at ten seconds**. Long paths, shot accuracy, pickup success and match scores need field checks. See [how Bob Lab works](docs/HANDOFF.md) for the underlying assumptions.

**Shots CSV** uses field inches. Time zero is the release frame. A scoring check appears on the first frame at or after the exact crossing. The elapsed flight time can be up to one tick shorter than the difference between frame times. Unfinished shots have no result or suggested shift. Use **Misses only** to filter the export.

## Lab profiles

A turns the chassis with a simple controller. B turns a turret and waits for a stop. C leads during travel. D also changes hood angle. Hold F or Circle for automatic feed. Space or R1 requests manual release. Intake starts on. Tap I or R2 to toggle and hold R or L2 to reverse. **Controls** lets you remap lab inputs or select field-relative drive using estimated heading. Save changes to keep them in your local Java preferences. R has its own fixed layout.

**Tune** resets the run. Try changing just one value. Readiness is a gate index. It does not predict scoring probability. **Compare** runs A–D on matched seeds. A recorded lab tape can also supply identical commands to all four profiles. R uses different button meanings and is excluded from that comparison.

## Repeatable experiments

The build creates `sim/build/bob.jar`. The following commands run from the checkout root. The JAR accepts the same arguments after a rebuild. Use plain UTF-8 output when redirecting on Windows, for example in Command Prompt.

```sh
bash sim/run.sh build
java -jar sim/build/bob.jar test
java -jar sim/build/bob.jar demo > sim/build/test.bob
java -jar sim/build/bob.jar replay sim/build/test.bob
java -jar sim/build/bob.jar frames sim/build/test.bob > sim/build/frames.ndjson
java -jar sim/build/bob.jar demo C,1,31452,360,270,80,5,140,100,82,65,1,0,12.0,12,650 > sim/build/lab.bob
java -jar sim/build/bob.jar compare sim/build/lab.bob > sim/build/commands.csv
java -Xmx384m -jar sim/build/bob.jar batch 30 > sim/build/pairs.csv
```

**batch** runs A–D with consecutive seeds and the scripted pilot. Optional final argument, shown below, replaces the base profile. **demo** also accepts this line as its first parameter after the command. **compare** applies the input tape unchanged to A–D. That comparison preserves button presses and stick axes. It does not force identical paths or regenerate the driver's decisions.

```text
C,1,31452,360,270,80,5,140,100,82,65,1,0,12.0,12,650
```

Fields in order are profile, red +1 or blue −1, seed, travel °, slew °/s, camera lag ms, loss %, feed ms, scatter % of assumed spread, pickup % per eligible attempt, readiness threshold, drift scale, partner tip interval in seconds (0 disables), release height in inches, battery voltage and R ball spacing in milliseconds. UI batch limit is 30 pairs, CLI limit 500. Inspect a single seed before drawing conclusions from aggregates.

## Private TeleOp recordings

Choose **TeleOp CSV** and select a raw recording in the format written by PollenTeleOpRecorder. Test with [synthetic-teleop.csv](examples/synthetic-teleop.csv). The browser keeps the raw file local. It sends a derived input tape to the loopback server, with no notes. No automatic upload. Keep all actual recordings, screenshots containing private data, generated traces and exported tapes out of Git.

- Import resamples sticks, triggers, R1 and L1 at 50 Hz for up to 120 s. R keeps the analog trigger difference. The lab profiles use a 0.1 threshold. Samples older than 250 ms become neutral. Idle gaps are expected in v88 logs.
- The lilac outline uses recorded READY positions relative to the first usable pose. It interpolates only across gaps of at most 250 ms. The initial field alignment is assumed. Missing odometry has no outline.
- The solid robot is a new simulation. Actual field layout, camera frames, driver intent, real shots and the Circle and drainer buttons cannot be recovered from these columns. A saved input tape omits the private pose overlay. Open the CSV again to view that overlay.

Read [the engineering handoff](docs/HANDOFF.md) for the model, test evidence, known limitations and work split.
