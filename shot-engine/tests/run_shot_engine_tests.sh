#!/usr/bin/env bash
set -euo pipefail

# Pure-Java 8 zero-Gradle verification suite for Messi7 Shot Engine.
# Requires ONLY a standard JDK (javac + java).

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SHOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
BUILD_DIR="$(mktemp -d "${TMPDIR:-/tmp}/messi7-test.XXXXXX")"
trap 'rm -rf "$BUILD_DIR"' EXIT

echo "=== [1/3] Compiling Messi7 Shot Engine (--release 8 -Xlint:all -Werror) ==="
javac --release 8 -Xlint:all -Werror -encoding UTF-8 -d "$BUILD_DIR" \
    "$SHOT_DIR/java/ShotEngine.java" \
    "$SHOT_DIR/java/ShotTableM7.java" \
    "$SHOT_DIR/java/Messi7Engine.java" \
    "$SHOT_DIR/java/Messi7TableGen.java" \
    "$SCRIPT_DIR/Messi7DeskTest.java"

echo "=== [2/3] Generating & self-verifying FIT_A messi7_shot_table.bin ==="
java -cp "$BUILD_DIR" org.firstinspires.ftc.teamcode.aim.Messi7TableGen \
    --out "$BUILD_DIR/messi7_regen.bin"

echo "=== [3/3] Running Messi7DeskTest ==="
java -cp "$BUILD_DIR:$SHOT_DIR/data" org.firstinspires.ftc.teamcode.aim.Messi7DeskTest \
    "$SHOT_DIR/data/messi7_shot_table.bin" \
    "$BUILD_DIR/messi7_regen.bin"
