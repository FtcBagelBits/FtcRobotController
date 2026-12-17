# Bob Lab • Team 31452

A local Java 17 simulator for a two-minute BIOBUZZ pollen drill. It runs on the laptop with no Control Hub. It has no deployment path and makes no changes to robot settings. The team-owned code used by this build is on the v88 student cleanup branch.

## Start here

From the checkout root with a JDK 17 or newer, run the command for your laptop. No Gradle sync, Android SDK or Node installation is needed for normal practice.

| System | Test | Start |
|---|---|---|
| macOS or Linux | `bash sim/run.sh test` | `bash sim/run.sh` |
| Windows Command Prompt | `sim\\run.cmd test` | `sim\\run.cmd` |
| Windows PowerShell | `.\\sim\\run.cmd test` | `.\\sim\\run.cmd` |

The scripts compile on every launch, using the laptop's checkout. If a JDK can't be found, set JAVA_HOME to a full JDK or the bundled Android Studio runtime that includes javac. The scripts check common Android Studio paths. Run `java -version` and `javac -version` when troubleshooting. If a browser doesn't open, copy the complete localhost URL printed by Java, including the part after the hash. Keep the terminal open. Quit from the top bar or press Ctrl+C. Each new tab gets an independent field, and Quit ends the server for all its tabs.

## Bob Lab 1.3 · Local CAD and release height

You can drive and review shots with the built-in schematic. For the detailed robot, obtain the private team update ZIP from a mentor and run this in the checkout with Python 3.8+.

```sh
python3 sim/install-cad.py "$HOME/Downloads/Bob-Lab-1.3.zip"
```

On Windows, use `py -3 sim/install-cad.py "$HOME\Downloads\Bob-Lab-1.3.zip"` in PowerShell. Reload the app after installation. The installer verifies one mesh and stores it in your home folder under .bob-lab/assets. Keep CAD, design files, screenshots, transfer packages, raw logs and generated builds outside source control. Do not use an earlier kit that embeds the model in the JAR.

**Tune → Release height** sets the modeled height of the ball center at separation. The 12-inch default is an estimate. Measure it on Bob. Planner, flight, alternate trajectory, comparisons and review share this height. The shot panel shows feed command duration through release, rounded to controller ticks. Save new .bob tapes with this version. Earlier tapes can be kept but use a different model.

## V4 CAD

- Open **V4 CAD** to orbit the robot. Scroll to zoom. Use **Solo** to isolate a layer, **Show all** to restore the assembly and **Separate layers** for an exploded view. The turret preview slider has no effect on the drill.
- Select **3D** or open **Review shots** to see the V4 model. In the inspector, clear **Use V4 in 3D & replay** to return to the schematic. If the browser lacks WebGL 2 the schematic remains available.
- In 2D, select **Overlays → V4 footprint & wall gap**. Mint outlines the lower assembly, gold the rotating upper. A negative gap turns the lower outline red. This compares CAD extents with the four simulated perimeter walls, even if the original 18-inch collision square lets you get closer.
- Geometry is displayed at scale. The model assumes a yaw joint and holds pitch at the exported pose. Hood pitch is fixed in the mesh. The visual turret axis is inferred. The physical camera, flight and collision models still need calibration. Look for bob-lab-1.3 in the footer.

## Driving and review

- **Arrow keys** move relative to Bob. Under **Controls**, choose **Overhead field** if you want Up to stay toward the top of the field after Bob turns. The same setting applies to the left stick. The 3D camera can rotate independently.
- **Controls** lets you click a primary or alternate key and press a replacement. You can reassign standard controller buttons, too. Analog stick axes are fixed. **Save controls** writes these settings to the Java preferences of your local computer user. **Restore defaults** then **Save controls** clears your changes.
- **Intake starts on.** Press I, tap R2, or click the intake button once to toggle. Reverse temporarily overrides intake. Four balls still fill the robot. Your setting lasts for the live session, including resets and the demo. Replays and TeleOp imports honor their own recorded commands. The headless comparison pilot keeps its original v1 policy.
- **3D** switches from overhead to a rotatable perspective view. Drag to orbit and scroll to zoom. Choose **Reset view** to recenter. The Pinpoint, tag and recording overlays remain available in 2D.
- **Review shots** pauses the drill. Choose any release, filter misses, change view, scrub the flight, loop it or watch at one-tenth speed. Close to return to your paused run. Use **Save run** before resetting if you want to reopen the shots later.
- **Go to release frame** takes you to the frame that first shows the departure in the run log. Use **−20 ms** and **+20 ms** to inspect adjacent frames. **Latest** returns to the end of the recording. At the end of a live drill with time remaining, **+20 ms** advances the simulation one tick. Imported runs stay read-only.
- **Shots CSV** exports one row per release. Select **Misses only** to export just the misses. The release timestamp matches the timeline. Flight time includes the first tick of motion already visible in that frame. An unfinished shot is marked **In flight** with empty check and alternative fields. Coordinates are field inches. The file contains simulated results only.
- **Yellow** shows the original flight. The miss headline measures how far the ball was outside the rectangular scoring window. The numbers beneath measure from its center. **Mint** marks an example release position and arc for the same launch, with the same velocity, timing and scatter. Left, right, up and down refer to the overhead field, even when the camera rotates. The dashed squares mark release positions. Bob can continue moving in the replay.
- A low shot or an unavailable cell cannot be fixed by moving the release alone. Some trajectories have no possible release within the model's walls and side constraints. An unfinished flight gets no verdict. Suggestions apply only to the recorded simulation. Bob may aim differently from a new spot.

## Five-minute practice

1. Start with **Watch a demo**. The pilot drives and requests shots. Pause with P, drag the timeline, then click an event or **Inspect this frame**. Turn on the tag inset and Pinpoint outline in **View options**.
2. Reset and choose **You**. Select C and hold F or Circle. Watch the first tip. Drive to the other side of the hive and collect pollen by touching it with the front roller with intake enabled. The active cell changes sides when the hive tips. An angle limit or lost camera can block feeding.
3. Try **B** while driving sideways. Bob should wait for the chassis to settle. **C** can release on a steady strafe. In **A** automatic aim turns the entire chassis. **D** adds a moving hood.
4. Use **Tune** for a local experiment. Change one factor. Use **Compare** to run 5 or 30 matched seeds. Save CSV results. The demo is a scripted exercise with simplified pickup and flight. Results have no match-score calibration.
5. Save a .bob file before resetting or changing profiles. Open it to replay. **Save run** saves the whole tape even while reviewing part of it. Each replay is read-only. A paused live session can resume from the end of its recorded history. To continue after reviewing an earlier point, play to the end and resume, or drag to the latest tick.

| Action | Keyboard | Standard PS controller mapping |
|---|---|---|
| Drive and strafe | ↑ ↓ ← → or W S A D | Left stick |
| Turn and override automatic feed | Q E | Right stick X |
| Toggle intake | I | R2 |
| Reverse and clear jam | R | L2 |
| Allow auto feed while held | F | Circle |
| Request manual feed | Space | R1 |
| Pause or resume | P | Options |
| Simulate partner tip or jam | T or J | Tip button or keyboard |
| Hide all tags or half of them | Hold V or H | Keyboard |
| Simulate lost odometry | Hold O | Keyboard |

**Use Chrome or Edge with the controller connected by USB.** Press a button, then center both sticks. The page uses the first standard-mapped controller. Keyboard always works. Leave the tab or disconnect the controller to pause manual driving. Release all buttons before resuming. Pause freezes simulated time. A partial feed can resume if a control is deliberately held again. Manual feed overrides aiming and readiness checks. These are simulator controls, including hold-to-feed Circle. No drainer, full match INIT menu or preset autonomous route is bound here.

## Repeatable experiments

The build creates `sim/build/bob.jar`. The following commands run from the checkout root. The JAR accepts the same arguments after a rebuild. Use plain UTF-8 output when redirecting on Windows, for example in Command Prompt.

```sh
bash sim/run.sh build
java -jar sim/build/bob.jar test
java -jar sim/build/bob.jar demo > sim/build/test.bob
java -jar sim/build/bob.jar replay sim/build/test.bob
java -jar sim/build/bob.jar frames sim/build/test.bob > sim/build/frames.ndjson
java -jar sim/build/bob.jar compare sim/build/test.bob > sim/build/commands.csv
java -Xmx384m -jar sim/build/bob.jar batch 30 > sim/build/pairs.csv
```

**batch** runs A–D with consecutive seeds and the scripted pilot. Optional final argument, shown below, replaces the base profile. **demo** also accepts this line as its first parameter after the command. **compare** applies the input tape unchanged to A–D. That comparison preserves button presses and stick axes. It does not force identical paths or regenerate the driver's decisions.

```text
C,1,31452,360,270,80,5,140,100,82,65,1,0,12.0
```

Fields in order are profile, red +1 or blue −1, seed, travel °, slew °/s, camera lag ms, loss %, feed ms, scatter % of assumed spread, pickup % per eligible attempt, readiness threshold, drift scale, partner tip interval in seconds (0 disables), then release height in inches. UI batch limit is 30 pairs, CLI limit 500. Inspect a single seed before drawing conclusions from aggregates.

## Private TeleOp recordings

Choose **TeleOp CSV** and select a raw recording in the format written by PollenTeleOpRecorder. Test with [synthetic-teleop.csv](examples/synthetic-teleop.csv). The browser keeps the raw file local. It sends a derived input tape to the loopback server, with no notes. No automatic upload. Keep all actual recordings, screenshots containing private data, generated traces and exported tapes out of Git.

- Import resamples sticks, triggers, R1 and L1 at 50 Hz for up to 120 s. Trigger threshold is 0.1. Samples older than 250 ms become neutral. Idle gaps are expected in v88 logs.
- The lilac outline uses recorded READY positions relative to the first usable pose. It interpolates only across gaps of at most 250 ms. The initial field alignment is assumed. Missing odometry has no outline.
- The solid robot is a new simulation. Actual field layout, camera frames, driver intent, real shots and the Circle button cannot be recovered from these columns. A saved input tape omits the private pose overlay. Open the CSV again to view that overlay.

Read [the engineering handoff](docs/HANDOFF.md) for the model, test evidence, known limitations and work split.
