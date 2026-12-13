#!/usr/bin/env bash
# Print what a hive auto will drive: collection trip out and back (turnarounds included), time
# budgets and a simulated run, from the code's default INIT rows. Computer only; needs Java 17+.
# Usage: bash tools/hive-route-plan.sh [MODE] [TIP_SECONDS|sweep [WORKING_S IDLE_S]]   (also: bash tools/ftc.sh routes ...)
# MODE: primary-angled, secondary-angled, primary, secondary, primary-fast,
#       primary-garden-angled, primary-side-flower (default: all).
set -euo pipefail
repo_dir="$(cd "$(dirname "$0")/.." && pwd)"
build_dir="$(mktemp -d)"
trap 'rm -rf "$build_dir"' EXIT
main="$repo_dir/TeamCode/src/main/java"
tests="$repo_dir/TeamCode/src/test/java"
# -sourcepath pulls in only the classes the planner uses (all plain Java, no FTC SDK).
javac --release 8 -nowarn -d "$build_dir" -sourcepath "$tests:$main" \
  "$tests/org/firstinspires/ftc/teamcode/pollen/PollenRoutePlan.java" 2>&1 | { grep -v '^Note:' || true; }
java -cp "$build_dir" org.firstinspires.ftc.teamcode.pollen.PollenRoutePlan "$@"
