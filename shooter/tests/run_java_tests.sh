#!/usr/bin/env bash
set -euo pipefail

# Self-contained Real-Java Cross-Robot Test Runner for FsaShooter.java.
# Requires ONLY standard JDK (javac + java); zero Gradle or Android SDK needed.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SHOOTER_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
BUILD_DIR="$(mktemp -d "${TMPDIR:-/tmp}/fsa-shooter-test.XXXXXX")"
trap 'rm -rf "$BUILD_DIR"' EXIT

javac --release 8 -Xlint:all -Werror -d "$BUILD_DIR" \
    "$SCRIPT_DIR"/stubs/com/qualcomm/robotcore/hardware/*.java \
    "$SCRIPT_DIR"/stubs/com/qualcomm/robotcore/util/*.java \
    "$SCRIPT_DIR"/stubs/org/json/*.java \
    "$SHOOTER_DIR/dropin/FsaShooter.java" \
    "$SCRIPT_DIR/FsaShooterCrossRobotTest.java"

java -cp "$BUILD_DIR" org.firstinspires.ftc.teamcode.FsaShooterCrossRobotTest
