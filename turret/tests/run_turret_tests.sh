#!/usr/bin/env bash
set -euo pipefail

# Pure-Java 8 zero-Gradle 1 kHz verification suite for TurretFfModel & FsaTurretCore.
# Requires ONLY a standard JDK (javac + java).

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TURRET_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
BUILD_DIR="$(mktemp -d "${TMPDIR:-/tmp}/fsa-turret-test.XXXXXX")"
trap 'rm -rf "$BUILD_DIR"' EXIT

javac --release 8 -Xlint:all -Werror -encoding UTF-8 -d "$BUILD_DIR" \
    "$TURRET_DIR/dropin/TurretFfModel.java" \
    "$TURRET_DIR/dropin/FsaTurretCore.java" \
    "$SCRIPT_DIR/FsaTurretDeskTest.java"

java -cp "$BUILD_DIR" FsaTurretDeskTest
