#!/usr/bin/env bash
set -euo pipefail

# Self-contained Pure-Java-8 Verification Suite for shot-engine/java/*.java.
# Requires ONLY standard JDK (javac + java); zero Gradle or Android SDK needed.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SHOT_ENGINE_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
TMP_DIR="$(mktemp -d "${TMPDIR:-/tmp}/shot-engine-test.XXXXXX")"
trap 'rm -rf "$TMP_DIR"' EXIT

CLASSES_DIR="$TMP_DIR/classes"
mkdir -p "$CLASSES_DIR"

echo "==> Compiling shot-engine/java/*.java + ShotEngineCrossRobotTest.java (Java 8, -Xlint:all -Werror)..."
javac --release 8 -Xlint:all -Werror -d "$CLASSES_DIR" \
    "$SHOT_ENGINE_DIR"/java/*.java \
    "$SCRIPT_DIR/ShotEngineCrossRobotTest.java"

echo "==> Checking ShotTableGen --help..."
java -cp "$CLASSES_DIR" org.firstinspires.ftc.teamcode.aim.ShotTableGen --help > "$TMP_DIR/help.txt"
grep -q -- "--verify-zaganos" "$TMP_DIR/help.txt"
grep -q -- "--hood-steps" "$TMP_DIR/help.txt"

echo "==> Running ShotTableGen --verify-zaganos + exact byte comparison against data/m7_shot_table.bin..."
java -cp "$CLASSES_DIR" org.firstinspires.ftc.teamcode.aim.ShotTableGen \
    --verify-zaganos \
    --out "$TMP_DIR/zaganos.bin"

cmp -s "$TMP_DIR/zaganos.bin" "$SHOT_ENGINE_DIR/data/m7_shot_table.bin"
echo "[PASS] Generated zaganos.bin matches shot-engine/data/m7_shot_table.bin byte-for-byte ($(wc -c < "$TMP_DIR/zaganos.bin") bytes)"

echo "==> Generating non-ZAGANOS fixed-hood direct-drive robot table..."
java -cp "$CLASSES_DIR" org.firstinspires.ftc.teamcode.aim.ShotTableGen \
    --hood-steps 1 --hood-min 62 \
    --rpm-min 2500 --rpm-max 4500 --preferred-max-rpm 4200 \
    --wheel-radius-in 1.0 --slip-factor 0.65 \
    --ball-mass-kg 0.15 --ball-radius-m 0.06 --drag-cd 0.47 \
    --target-z 72 --target-radius 9 --target-tilt-deg 0 --launch-z 14 \
    --dist-min 40 --dist-max 130 --dist-steps 8 \
    --vr-max 60 --vt-max 60 \
    --out "$TMP_DIR/other.bin"

echo "==> Running ShotEngineCrossRobotTest (ShotTableM7 + BucketShotSolver on both tables)..."
java -cp "$CLASSES_DIR" org.firstinspires.ftc.teamcode.aim.ShotEngineCrossRobotTest \
    "$TMP_DIR/zaganos.bin" "$TMP_DIR/other.bin"
