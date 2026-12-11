# Team constraints and strategy

Rules every robot-code change must respect, and the team's current goals. Read this before
designing a feature. Match-by-match autonomous decisions are in [match strategy](POLLEN_MATCH_STRATEGY.md);
the turret robot's untested assumptions are in [turret baseline](POLLEN_TURRET_BASELINE.md).

## Game rules we design around

| Rule | Source | What it means for code |
| --- | --- | --- |
| A robot may not CONTROL more than **4 scoring elements** at once; pollen and nectar count together | Competition Manual G407 (section 11.4.3, TU12) | Never pick up a fifth ball. Clear the robot before collecting; keep the intake off while driving in collection autos |
| Every robot starts touching **4 preloaded pollen** | Competition Manual 10.3.4 (TU10) | Autos start full: no pickup before the first volley |
| PARK at the end of the match counts toward the SWARM ranking point | Drive team, 2026-11-20 | Protect the park: collection trips budget their way back |
| Our hive cell needs about **8 balls** to tip | Drive team, 2026-11-20 | Once our cell is UP, the Secondary's return volley fires as soon as it arrives, without checking UP again |

Check the current manual and team updates at [ftc.game](https://ftc.game) before relying on a rule.

## Drive team and hardware

- **One controller.** There is no gamepad 2. Every feature must work on gamepad 1, which is a
  PS5 controller.
- **The drive coach watches the field, not the controller.** Critical feedback to the driver
  must not depend on anyone looking at the controller: use rumble and robot behavior. The light
  bar is extra information only.
- **Install is over Wi-Fi only.** A USB-C connection to the Control Hub has never worked; do not
  plan around it ([robot connection](ROBOT_CONNECTION.md)).

## INIT rules (every auto and TeleOp mode)

- Defaults must be right: place the robot, pick the mode, INIT, START, with no edits.
- Every behavior stays changeable during INIT. Rows to check or change come first; rows nobody
  changes go last.
- Any setting changed from its default must be obvious on the screen. Saved changes can later be
  promoted to code defaults (`tools/hive-promote-defaults.py`).
- Match autos always run LIVE. The hive menu's Execution row is never saved and every INIT resets
  it to LIVE, so a forgotten DRY test cannot make a match auto sit still.
- Alliance defaults to autodetect from the hive the camera sees, with a manual red/blue override.

## Aiming

- **Angled autos aim by the calculated angle** from the start position, the shot spot and the
  aim target. The camera only decides **when** to shoot (our cell UP), never where.
- **The turret is held straight ahead** (`PollenTurretHold`) because it does not yet turn reliably
  all the way, so Circle turns the whole robot. Aiming with the turret is the goal once it turns
  reliably; until then no code should aim with it.

## Current goals

**Events:** compete at the December 12, 2026 tournament, mainly for match experience. The
target event is the Notre Dame tournament in February.

**Meet 3 goals** (team meeting notes, 2026-11-30):

1. Cut the time spent finding and picking up pollen.
2. Cut the time from pickup to shot: fix the feeder, and get the turret to shoot from many places.
3. Cut the time from the first shot to the pollen being in the hive.
4. Keep the launcher spinning at about 500 ticks/s all the time.
5. Change launch power with distance from the hive (Circle does this now; the slope is a guess).

## Ideas held back, and what each one needs first

| Idea | Needs first |
| --- | --- |
| Stop the intake automatically at 4 balls; buzz per ball | A sensor at one point of the intake (another team uses a REV Color Sensor V3). The limit itself is known: 4 (G407) |
| Shoot while driving | Shot-chart data. First step: Circle keeps its heading lock while the driver strafes |
| Auto-drive to the best shot spot | A shot chart that shows a best spot |
| Aim with the turret | A turret that turns reliably all the way, and a turret angle sensor or calibration |
