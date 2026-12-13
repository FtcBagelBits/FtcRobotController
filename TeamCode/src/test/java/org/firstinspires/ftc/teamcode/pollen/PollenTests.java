package org.firstinspires.ftc.teamcode.pollen;

import org.junit.Test;

/**
 * The PollenBot computer tests, runnable from Android Studio on any laptop: open this file and
 * click the green arrow next to {@code class PollenTests}, or right-click it and choose Run.
 * No robot is needed. From a terminal: {@code gradlew :TeamCode:testDebugUnitTest}.
 *
 * Each test below runs one test program. A program throws an AssertionError that says what
 * went wrong as soon as one of its checks fails, so a red test's message is the place to start.
 * These are the same programs tools/test-pollen-sequence.sh runs (that script also runs the
 * Python analysis tests, for mentors).
 */
public class PollenTests {
    @Test public void collectionPractice() { PollenCollectionTest.main(NO_ARGS); }
    @Test public void hiveBenchmark() { PollenHiveBenchmarkTest.main(NO_ARGS); }
    @Test public void hiveCameraJson() throws Exception { PollenHiveCameraTest.main(NO_ARGS); }

    @Test public void hiveDiagnostics() throws Exception { PollenHiveDiagnosticsTest.main(NO_ARGS); }
    @Test public void hiveHardware() { PollenHiveHardwareTest.main(NO_ARGS); }

    @Test public void hive() { PollenHiveTest.main(NO_ARGS); }
    @Test public void hiveRecovery() { PollenHiveRecoveryTest.main(NO_ARGS); }
    @Test public void hiveAim() { PollenHiveAimTest.main(NO_ARGS); }
    @Test public void circleShot() { PollenCircleShotTest.main(NO_ARGS); }
    @Test public void gyroDrift() { PollenGyroDriftTest.main(NO_ARGS); }
    /** Shot log, controller light, launcher watch and PIDF, agitator back-off. */
    @Test public void shots() { PollenShotTest.main(NO_ARGS); }

    private static final String[] NO_ARGS = {};

    /** PollenBot TeleOp's INIT menu. */
    @Test public void manualLauncher() { PollenManualLauncherTest.main(NO_ARGS); }
    @Test public void teleOpMenu() { PollenTeleOpTuningTest.main(NO_ARGS); }

    /** Odometry autos against a simulated robot (a stand-in, not the real robot). */
    @Test public void odometry() { PollenOdometryTest.main(NO_ARGS); }

    /** TeleOp recording, rehearsal marks and the Control Hub storage budgets. */
    @Test public void recording() throws Exception { PollenRecordingTest.main(NO_ARGS); }
}
