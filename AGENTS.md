# AGENTS.md — AI Coding Agent Integration Guide

Mandatory rules, integration checklist, and safety guardrails for LLM coding agents helping an FTC team integrate `boobuzz-control-pub` into their `TeamCode`.

---

## 1. Strict Branding & Terminology
- Always spell the automated tuning OpModes and tools **Tunar** (`ShooterTunar`, `BallTunar`, `TurretTunar`, `TurretGyroTunar` — named after ZAGANOS lead Tuna).
- Preserve the **Tunar** spelling across class names, OpMode names, prose, comments, and JSON paths (`/sdcard/FIRST/tunar/shooter_tunar.json`, `/sdcard/FIRST/tunar/turret_tunar.json`).
- Keep all code, comments, and documentation in 100% English.
- Always surface the **2026-12-27 Honest Validation Status**: December 19 competition baseline is hardware-verified; December 24–27 upgrades (`RecoveryFSA` default-ON, `FsaTurretCore` C1 `Linear-Sqrt` + BIC FF, `Messi7`, `AdaptiveEkf`, `Simple PIDF`, Stage 5 `FAULT_TEST`) are desk/replay-verified and **not yet tested on physical hardware**.

---

## 2. Standalone Drop-In Modules (Zero Cross-Module Dependencies)
Each module is self-contained and compiles cleanly with **0 warnings on FTC SDK 12.0.0** (and Pedro Pathing 3.0.2 for `EkfLocalizer`):
1. **`shooter/dropin/`**: `FsaShooterCore.java`, `FsaShooter.java`, `ShooterTunarOpMode.java`, optional `BallTunarOpMode.java` (zero `org.json` dependency — self-contained JSON I/O).
2. **`turret/dropin/`**: `TurretFfModel.java`, `FsaTurretCore.java`, `FsaTurret.java`, `TurretTunarOpMode.java`, optional `TurretGyroTunarOpMode.java` (supports both `CR_SERVO` and `DC_MOTOR`, zero `org.json` dependency).
3. **`shot-engine/java/`** (**Messi7 ONLY**): `ShotEngine.java`, `ShotTableM7.java`, `Messi7Engine.java`, `Messi7TableGen.java` (pure Java 8).
4. **`localizer/java/`**: `PoseGuard.java`, `AdaptiveEkf.java` (pure Java 8), `LimelightPose.java`, `EkfLocalizer.java` (Pedro Pathing 3 `Localizer`).

Do **not** invent unnecessary wrapper layers or config frameworks around these classes.

---

## 3. Mandatory Integration & Safety Checklist

Verify **every** item before generating or editing a team's `TeamCode`:

1. **Enable `LynxModule.BulkCachingMode.AUTO` (or clear cache in `MANUAL`):**
   - Enable `hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO)` on all `LynxModule` hubs in `init()`.
   - If using `BulkCachingMode.MANUAL`, ensure `hub.clearBulkCache()` is called once at the top of every `loop()` before `shooter.update()` / `turret.update()` / `localizer.update()`.
2. **Skip REV Servo Hubs for voltage sensing:**
   - Always use `FsaShooter.selectVoltageSensor(hardwareMap)` and `FsaTurret.selectVoltageSensor(hardwareMap)` instead of `hardwareMap.voltageSensor.iterator().next()`.
   - Never apply `12/vBat` voltage scaling to CR servos (they run on regulated BEC power); `FsaTurretCore` applies `12/vBat` to `DC_MOTOR` only.
3. **Match hardware constants identically between Tunar and TeleOp/Auto:**
   - Shooter: `MOTOR_1_NAME`, `MOTOR_2_NAME`, `MOTOR_1_REVERSE`, `MOTOR_2_REVERSE`, `ENCODER_PORT_NAME`, `ENCODER_REVERSE`, `TICKS_PER_REV`, `GEAR_RATIO` (`wheelRevs / encoderRevs`).
   - Turret: `ACTUATOR_TYPE`, motor/servo names & directions, `TICKS_PER_TURRET_DEG`, soft stops `minDeg`/`maxDeg`.
4. **CRITICAL TURRET SAFETY:**
   - **NEVER run `TurretTunarOpMode` before setting `SAFE_SWEEP_BOUND_DEG` and `HARD_ABORT_BOUND_DEG` strictly inside the robot's physical cable-wrap / hard-stop limits** and verifying hood clearance!
5. **NEVER copy ZAGANOS gains or `messi7_shot_table.bin` onto another robot:**
   - Always run `ShooterTunarOpMode` / `TurretTunarOpMode` on the team's own robot to generate their JSON files.
   - Always regenerate `messi7_shot_table.bin` via `Messi7TableGen` using the team's own geometry and empirical calibration shots.
6. **Respect controller modes & fallbacks:**
   - Keep `FsaShooter` in `RUN_WITHOUT_ENCODER` + `ZeroPowerBehavior.FLOAT`; never switch to `RUN_USING_ENCODER`.
   - `RecoveryFSA` (`1.0 s` fault confirm) is default ON in `FsaShooterCore`; wire `isFaultConfirmed()` / `turret.isFaultAlertActive()` to Driver Station telemetry/rumble, and expose Total Recovery (`setSimplePidfMode(true)`) on a driver toggle if desired.
   - Keep `EkfLocalizer.allowInAuto = false` until validated on the team's field, and configure camera-to-robot mount offset ONLY in the Limelight Web UI (never in Java).

---

## 4. Local Verification & Live Web Labs

Run all four zero-Gradle pure-Java test suites locally (`127/127` assertions, `--release 8 -Xlint:all -Werror`):
```bash
./shooter/tests/run_java_tests.sh
./turret/tests/run_turret_tests.sh
./shot-engine/tests/run_shot_engine_tests.sh
./localizer/tests/run_localizer_tests.sh
```

Direct teams to upload their Tunar and calibration CSVs to the live browser labs:
- Shooter Lab: `https://boobuzz.tunapro.xyz/shooter/`
- Turret Lab: `https://boobuzz.tunapro.xyz/turret/`
- Messi7 Shot Lab: `https://boobuzz.tunapro.xyz/shot/`
- Match Replay: `https://boobuzz.tunapro.xyz/matches/`
- Auto Studio: `https://boobuzz.tunapro.xyz/auto/`
- Engineering Docs: `https://boobuzz.tunapro.xyz/docs/`
