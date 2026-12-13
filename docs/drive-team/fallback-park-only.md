# Park only (no shooting)

**Emergency Odo Park** doesn't shoot. It waits for the start delay, then drives straight **forward**
(turret end first, like every auto) and stops. We use it for testing, or if the launcher is broken and we only want the LEAVE points.

**Emergency Timed Park** does the same job by time. It is for **emergencies only**: use it when
the odometry sensor isn't working.

| Mode | How it drives | Default |
| --- | --- | --- |
| **Emergency Odo Park** (group *3 Emergency*) | Measures the distance with odometry | 55 cm (about 22 in) forward, power 0.60 |
| **Emergency Timed Park** (group *3 Emergency*) | Drives for a set time | 2.0 s forward at power 0.20 (about 55 cm) |

## Buttons during INIT

| Button | Emergency Odo Park | Emergency Timed Park |
| --- | --- | --- |
| D-pad UP / DOWN | Start delay +/- 0.5 s | Start delay +/- 0.5 s |
| D-pad RIGHT / LEFT | Distance +/- 5 cm | Drive time +/- 0.05 s |
| R1 / L1 | Power +/- 0.05 | Power +/- 0.05 |
| R3 / L3 | Park margin +/- 0.5 s | Park margin +/- 0.5 s |
| Triangle | Back to the defaults | Back to the defaults |

Park margin defaults to 1.0 s. It limits the latest selectable start delay.

Even Park can run the intake during travel. Count what remains aboard before TeleOp.

## Placement

These drive **straight forward** from wherever the robot is: the turret end goes first. Point
the robot's front where you want it to go, so that straight ahead of it is clear and ends partly in the loading zone if you want PARK points too. Ask a programmer
how far to set the distance for that start. Don't drive the straight diagonal from the middle of
the audience wall: it hits the hive frame.

Check for **Build `pollen-hive-v75`** and `READY - waiting for START` before START.
