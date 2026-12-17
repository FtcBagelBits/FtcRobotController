#!/usr/bin/env bash
# Recompile only the Java sources used by this desktop simulator.
set -euo pipefail
cd "$(dirname "$0")"
if [[ -z "${JAVA_HOME:-}" && -x "/Applications/Android Studio.app/Contents/jbr/Contents/Home/bin/javac" ]]; then
  export JAVA_HOME="/Applications/Android Studio.app/Contents/jbr/Contents/Home"
fi
if [[ -n "${JAVA_HOME:-}" ]]; then export PATH="$JAVA_HOME/bin:$PATH"; fi
command -v javac >/dev/null || { echo "Install a JDK 17 or newer, or set JAVA_HOME."; exit 1; }
mkdir -p build
out=$(mktemp -d build/classes.XXXXXX)
trap 'rm -rf "$out"' EXIT
javac --release 17 -encoding UTF-8 -d "$out" -sourcepath "../TeamCode/src/main/java:src" src/bob/*.java
mkdir "$out/web"
cp web/*.js web/*.css web/index.html "$out/web/"
jar --create --file "$out/bob.jar" --main-class bob.Main -C "$out" bob -C "$out" org -C "$out" web -C .. LICENSE
mv "$out/bob.jar" build/bob.jar
if [[ "${1:-}" != "build" ]]; then java -Xmx384m -jar build/bob.jar "$@"; fi
