#!/usr/bin/env bash
# Computer tests for the PollenBot code, plus the diagnostic tools (needs Java 17+ and python3).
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
# Compile the hardware-free tests and let javac find their production dependencies.
javac --release 8 -d "$test_build_dir" -sourcepath "$repo_dir/TeamCode/src/main/java:$repo_dir/TeamCode/src/test/java" \
  "$tests"/{PollenCollectionTest,PollenManualLauncherTest,PollenTeleOpTuningTest,PollenOdometryTest,PollenHiveTest,PollenRoutePlan,PollenHiveRecoveryTest,PollenHiveDiagnosticsTest,PollenHiveBenchmarkTest,PollenRecordingTest,PollenHiveAimTest,PollenCircleShotTest,PollenGyroDriftTest,PollenShotTest}.java
java -cp "$test_build_dir" $pkg.PollenCollectionTest
java -cp "$test_build_dir" $pkg.PollenManualLauncherTest
java -cp "$test_build_dir" $pkg.PollenTeleOpTuningTest
java -cp "$test_build_dir" $pkg.PollenOdometryTest
java -cp "$test_build_dir" $pkg.PollenHiveTest
java -cp "$test_build_dir" $pkg.PollenHiveRecoveryTest
java -cp "$test_build_dir" $pkg.PollenHiveDiagnosticsTest
java -cp "$test_build_dir" $pkg.PollenHiveBenchmarkTest
java -cp "$test_build_dir" $pkg.PollenRecordingTest
java -cp "$test_build_dir" $pkg.PollenHiveAimTest
java -cp "$test_build_dir" $pkg.PollenCircleShotTest
java -cp "$test_build_dir" $pkg.PollenGyroDriftTest
java -cp "$test_build_dir" $pkg.PollenShotTest
# Route planner (bash tools/ftc.sh routes): must run for every mode with the default rows.
java -cp "$test_build_dir" $pkg.PollenRoutePlan > "$test_build_dir/route-plan.txt"
grep -q "=== secondary-angled" "$test_build_dir/route-plan.txt"
java -cp "$test_build_dir" $pkg.PollenRoutePlan secondary-angled sweep > "$test_build_dir/sweep.txt"
grep -q "Never.*-.*-.*-.*0.00" "$test_build_dir/sweep.txt"
java -cp "$test_build_dir" $pkg.PollenRoutePlan secondary-angled sweep 28 26 > "$test_build_dir/targets.txt"
grep -q "work by 28.0, idle by 26.0" "$test_build_dir/targets.txt"
if grep -q CHECK "$test_build_dir/targets.txt"; then cat "$test_build_dir/targets.txt"; exit 1; fi
# The promote tool: saved Hub changes become the code defaults (on a scratch copy).
python3 "$repo_dir/tools/test-hive-promote.py"

python3 "$repo_dir/tools/test-hive-benchmark.py"

python3 "$repo_dir/tools/test-hive-download.py"
python3 "$repo_dir/tools/test-calibration-summary.py"

# TeleOp recordings: rehearsal marks become draft waypoints.
python3 "$repo_dir/tools/test-teleop-rehearsal.py"

# Hub storage report and checksum-verified prune (fake adb).
python3 "$repo_dir/tools/test-hive-storage.py"

# Run history: downloaded sessions become small committed summaries (fake sessions).
python3 "$repo_dir/tools/test-run-history.py"

# Shot chart: D-pad balls-scored marks by distance and speed (fake recordings).
python3 "$repo_dir/tools/test-shot-chart.py"
