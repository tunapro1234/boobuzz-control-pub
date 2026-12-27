#!/usr/bin/env bash
set -euo pipefail

# Pure-Java 8 zero-Gradle verification suite for FsaShooterCore.
# Requires ONLY a standard JDK (javac + java).

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SHOOTER_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
BUILD_DIR="$(mktemp -d "${TMPDIR:-/tmp}/fsa-shooter-test.XXXXXX")"
trap 'rm -rf "$BUILD_DIR"' EXIT

javac --release 8 -Xlint:all -Werror -encoding UTF-8 -d "$BUILD_DIR" \
    "$SHOOTER_DIR/dropin/FsaShooterCore.java" \
    "$SCRIPT_DIR/FsaShooterDeskTest.java"

java -cp "$BUILD_DIR" FsaShooterDeskTest
