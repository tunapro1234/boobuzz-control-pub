#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$(mktemp -d /tmp/localizer-test.XXXXXX)"
trap 'rm -rf "$OUT"' EXIT

echo "=== [1/2] Compiling PoseGuard + AdaptiveEkf + AdaptiveEkfDeskTest (--release 8 -Xlint:all -Werror) ==="
javac --release 8 -Xlint:all -Werror -d "$OUT" \
    "$ROOT/java/PoseGuard.java" \
    "$ROOT/java/AdaptiveEkf.java" \
    "$ROOT/tests/AdaptiveEkfDeskTest.java"

echo "=== [2/2] Running AdaptiveEkfDeskTest ==="
java -cp "$OUT" org.firstinspires.ftc.teamcode.localizers.AdaptiveEkfDeskTest
