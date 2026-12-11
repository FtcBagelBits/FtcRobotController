#!/usr/bin/env bash
# Computer tests for the PollenBot code, plus the field-route checker (needs Java 17+ and python3).
# Students: the same tests run from Android Studio (TeamCode/src/test/.../pollen/PollenTests.java).
set -euo pipefail
repo_dir="$(cd "$(dirname "$0")/.." && pwd)"
test_build_dir="$(mktemp -d)"
trap 'rm -rf "$test_build_dir"' EXIT
src="$repo_dir/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pollen"
tests="$repo_dir/TeamCode/src/test/java/org/firstinspires/ftc/teamcode/pollen"
pkg=org.firstinspires.ftc.teamcode.pollen
# PollenTests.java (the JUnit wrapper for Android Studio) is left out: it needs JUnit, which
# Gradle supplies. Everything else here is plain Java.
javac --release 8 -d "$test_build_dir" "$src/PollenSequence.java" "$src/PollenFeedRule.java" "$src/PollenConfig.java" "$src/PollenParkTuning.java" "$src/PollenShootTuning.java" "$src/PollenDriveCalibration.java" "$src/PollenFieldGeometry.java" "$src/PollenTeleOpTuning.java" "$src/PollenOdometryDrive.java" "$src/PollenOdoParkTuning.java" "$src/PollenAutoLog.java" "$src/PollenFacing.java" "$src/IsHiveReadyForShot.java" "$src/PollenHiveCalibration.java" "$src/PollenHiveCalibrationSession.java" "$src/PollenHiveSettings.java" "$src/PollenHiveRoute.java" "$src/PollenHiveMotion.java" "$src/PollenHiveAuto.java" "$src/PollenHiveTrace.java" "$src/PollenHiveBenchmarkPlan.java" "$src/PollenRunLog.java" "$src/PollenTeleOpRecorder.java" "$src/PollenHiveAim.java" "$src/PollenAlliance.java" "$src/PollenCircleShot.java" "$src/PollenHiveAnchor.java" \
  "$src/PollenLauncherPidf.java" "$src/PollenLauncherWatch.java" "$src/PollenShotLog.java" "$src/PollenShotLight.java" "$src/PollenAgitatorBackOff.java" \
  "$src/PollenCollectionSequence.java" "$tests/PollenCollectionTest.java" \
  "$tests/PollenSequenceTest.java" \
  "$tests/PollenParkTuningTest.java" \
  "$tests/PollenShootFirstTest.java" \
  "$tests/PollenMatSupportTest.java" \
  "$tests/PollenTeleOpTuningTest.java" \
  "$tests/PollenLoopTimingTest.java" \
  "$tests/PollenPresetExport.java" \
  "$tests/PollenOdometryTest.java" \
  "$tests/PollenHiveTest.java" "$tests/PollenRoutePlan.java" "$tests/PollenHiveDiagnosticsTest.java" \
  "$tests/PollenHiveBenchmarkTest.java" \
  "$tests/PollenRecordingTest.java" "$tests/PollenHiveAimTest.java" "$tests/PollenCircleShotTest.java" "$tests/PollenShotTest.java"
java -cp "$test_build_dir" $pkg.PollenSequenceTest
java -cp "$test_build_dir" $pkg.PollenCollectionTest
java -cp "$test_build_dir" $pkg.PollenParkTuningTest
java -cp "$test_build_dir" $pkg.PollenShootFirstTest
java -cp "$test_build_dir" $pkg.PollenMatSupportTest
java -cp "$test_build_dir" $pkg.PollenTeleOpTuningTest
java -cp "$test_build_dir" $pkg.PollenLoopTimingTest
java -cp "$test_build_dir" $pkg.PollenOdometryTest
java -cp "$test_build_dir" $pkg.PollenHiveTest
java -cp "$test_build_dir" $pkg.PollenHiveDiagnosticsTest
java -cp "$test_build_dir" $pkg.PollenHiveBenchmarkTest
java -cp "$test_build_dir" $pkg.PollenRecordingTest
java -cp "$test_build_dir" $pkg.PollenHiveAimTest
java -cp "$test_build_dir" $pkg.PollenCircleShotTest
java -cp "$test_build_dir" $pkg.PollenShotTest
# Route planner (bash tools/ftc.sh routes): must run for every mode with the default rows.
java -cp "$test_build_dir" $pkg.PollenRoutePlan > "$test_build_dir/route-plan.txt"
grep -q "=== secondary-angled" "$test_build_dir/route-plan.txt"
java -cp "$test_build_dir" $pkg.PollenRoutePlan secondary-angled sweep > "$test_build_dir/sweep.txt"
grep -q "Never.*-.*-.*-.*0.00" "$test_build_dir/sweep.txt"
java -cp "$test_build_dir" $pkg.PollenRoutePlan secondary sweep 28 26 > "$test_build_dir/targets.txt"
grep -q "work by 28.0, idle by 26.0" "$test_build_dir/targets.txt"
if grep -q CHECK "$test_build_dir/targets.txt"; then cat "$test_build_dir/targets.txt"; exit 1; fi
# Robot-code helpers that touch SDK hardware, against small SDK stand-ins (TeamCode/src/test/standins).
standins="$repo_dir/TeamCode/src/test/standins"
mkdir -p "$test_build_dir/standins"
javac --release 8 -nowarn -d "$test_build_dir/standins" -sourcepath "$standins/sdk:$standins/tests:$repo_dir/TeamCode/src/main/java" \
  "$standins/tests/org/firstinspires/ftc/teamcode/pollen/PollenTurretHoldTest.java" 2>&1 | { grep -v '^Note:' || true; }
java -cp "$test_build_dir/standins" $pkg.PollenTurretHoldTest
# Check the routes the Java presets actually drive against the CAD field model.
java -cp "$test_build_dir" $pkg.PollenPresetExport > "$test_build_dir/presets.json"
python3 "$repo_dir/tools/check-pollen-field-routes.py" --presets "$test_build_dir/presets.json"
# The promote tool: saved Hub changes become the code defaults (on a scratch copy).
python3 "$repo_dir/tools/test-hive-promote.py"

python3 "$repo_dir/tools/test-hive-benchmark.py"

python3 "$repo_dir/tools/test-hive-download.py"

# TeleOp recordings: rehearsal marks become draft waypoints.
python3 "$repo_dir/tools/test-teleop-rehearsal.py"

# Hub storage report and checksum-verified prune (fake adb).
python3 "$repo_dir/tools/test-hive-storage.py"

# Run history: downloaded sessions become small committed summaries (fake sessions).
python3 "$repo_dir/tools/test-run-history.py"

# Shot chart: D-pad balls-scored marks by distance and speed (fake recordings).
python3 "$repo_dir/tools/test-shot-chart.py"
