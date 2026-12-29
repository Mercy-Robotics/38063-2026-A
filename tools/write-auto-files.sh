#!/usr/bin/env bash
# Writes the Java routes as Kinetic Auto Builder files (project, paths, autos) into TeamCode/src/main/assets/kinetic.
# It OVERWRITES paths and autos edited in Kinetic, so it stops when files are there already; --force writes anyway.
# Needs only a JDK 8 or newer: no Gradle, Android SDK or robot.
# Usage: tools/write-auto-files.sh [--force] [output folder]
set -eu
cd "$(dirname "$0")/.."

SRC="TeamCode/src/main/java"
MAIN_CLASS="org.firstinspires.ftc.teamcode.kinetic.WriteAutoFilesMain"
MAIN_FILE="$SRC/org/firstinspires/ftc/teamcode/kinetic/WriteAutoFilesMain.java"

# javac: from JAVA_HOME if it has one, else from the PATH.
if [ -n "${JAVA_HOME:-}" ] && [ -x "$JAVA_HOME/bin/javac" ]; then
    JAVAC="$JAVA_HOME/bin/javac"
    JAVA="$JAVA_HOME/bin/java"
elif command -v javac >/dev/null 2>&1; then
    JAVAC="javac"
    JAVA="java"
else
    echo "javac was not found. Install a JDK (8 or newer) or set JAVA_HOME, then run this script again." >&2
    exit 1
fi

BUILD="$(mktemp -d "${TMPDIR:-/tmp}/write-auto-files.XXXXXX")"
trap 'rm -rf "$BUILD"' EXIT

"$JAVAC" -encoding UTF-8 -nowarn -sourcepath "$SRC" -d "$BUILD" "$MAIN_FILE"
"$JAVA" -cp "$BUILD" "$MAIN_CLASS" "$@"
