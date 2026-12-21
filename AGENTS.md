# AGENTS.md — AI Coding Agent Integration Guide

Mandatory rules, integration checklist, and safety guardrails for LLM coding agents helping an FTC team integrate `boobuzz-control-pub` into their `TeamCode`.

---

## 1. Strict Branding & Terminology
- Always spell the automated tuning OpModes and tools **Tunar** (`ShooterTunar`, `BallTunar`, `TurretTunar`, `AutoTunar` — named after ZAĞANOS lead Tuna).
- Preserve the **Tunar** spelling across class names, OpMode names, prose, comments, and JSON paths (`/sdcard/FIRST/tunar/shooter_tunar.json`). Never respell it with an `e` (the only exception is the historical CSV filename `shooter_tuner_11_candidates.csv` if referenced verbatim).

---

## 2. Default Integration Path (Keep It Simple!)
- **Start ONLY with [`shooter/dropin/`](shooter/dropin/):**
  1. `FsaShooter.java` (required)
  2. `ShooterTunarOpMode.java` (required — ~60 s, no balls/feeder needed)
  3. `BallTunarOpMode.java` (**optional** verification / fine-tuning — `FsaShooter`'s causal `DelayAligned_DuBall` + physics `0.024 * b0` ball-drop estimate already work out of the box across heavy steel, ZAĞANOS, light Stealth, 20 Hz, and 100 Hz robots)
- **Do NOT copy [`shooter/reference/`](shooter/reference/)** unless the user explicitly asks to study ZAĞANOS's full TeamCode.
- **Do NOT over-engineer:** Never invent extra wrapper layers, factories, or custom config frameworks around `FsaShooter`. Instantiate `FsaShooter` directly, configure hardware & `.loadJson()` (or full `FsaShooter.Config`), call `setTargetRpm(...)`, and call `update()` once per loop.

---

## 3. Mandatory LLM Integration Checklist & Guardrails

Verify **every** item below before generating or editing a team's `TeamCode`:

1. **Enable `LynxModule.BulkCachingMode.AUTO` (or clear cache in `MANUAL`):**
   - Always enable `hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO)` on all `LynxModule` hubs in `init()`.
   - If the team's OpMode uses `BulkCachingMode.MANUAL`, verify `hub.clearBulkCache()` is called once at the top of every `loop()` before `shooter.update()` — stale encoder velocity breaks FSA and the HMM detector.
2. **Ask for exact hardware details & match them identically everywhere:**
   - Motor hardwareMap names (`MOTOR_1_NAME`, `MOTOR_2_NAME` — `""`/`null` for 1-motor shooters) and polarity (`MOTOR_1_REVERSE`, `MOTOR_2_REVERSE`).
   - Encoder port (`ENCODER_PORT_NAME` — defaults to `MOTOR_1_NAME` when `""`; when separate, pass it as the 3rd arg to `new FsaShooter(m1, m2, enc, TICKS_PER_REV, vs)`), `ENCODER_REVERSE`, `TICKS_PER_REV` (`8192.0` REV Through Bore, `28.0` bare goBILDA 5202/5203 or NeveRest 1:1 motor shaft, `2048.0` Cypher, or `bare_CPR × internal_ratio` for geared output shafts), and `GEAR_RATIO` (`wheelRevs / encoderRevs`).
   - Voltage sensor: prefer `FsaShooter.selectVoltageSensor(hardwareMap)` + `.setVoltageSensors(hardwareMap.voltageSensor)` over `iterator().next()`.
   - Working RPM range (`WORKING_RPM_MIN`, `WORKING_RPM_MAX`).
   - **`GEAR_RATIO`, `ENCODER_REVERSE`, `TICKS_PER_REV`, and `ENCODER_PORT_NAME` MUST match identically** between `ShooterTunarOpMode` / `BallTunarOpMode` and TeleOp/Auto.
   - Optional manual ball profile override: `.setBallProfile(dropRpm, durationSec)` or `.setBallProfile(dropRpm, durationSec, calibRpm)` (leave `expectedBallDropRpm = 0.0` to use the physics `0.024 * plantAccel` auto-estimate).
3. **NEVER copy ZAĞANOS gains or `m7_shot_table.bin` onto another team's robot:**
   - Do **NOT** hardcode ZAĞANOS's `kS`, `kV`, `b0` (`plantAccel`), `deadTimeSec`, `coastTauSec`, or `expectedBallDropRpm`. Always run `ShooterTunarOpMode` on the team's own robot first.
   - If hardcoding gains without JSON, populate a full `FsaShooter.Config` (including `noiseStdRpm`, `coastTauSec`, `plantAccel`, `deadTimeSec`) — never drop `noiseStdRpm` or `coastTauSec`.
   - **NEVER copy ZAĞANOS's `shot-engine/data/m7_shot_table.bin`** onto another robot! Always regenerate a robot-specific `.bin` using `ShotTableGen` with the team's own target geometry (`--target-z`, `--target-radius`, `--target-tilt-deg`), hood range (`--hood-steps 1` for fixed hood), and empirically fitted ball/wheel physics.
4. **NEVER break `FsaShooter`'s motor mode or voltage compensation:**
   - `FsaShooter` enforces `RUN_WITHOUT_ENCODER` + `ZeroPowerBehavior.FLOAT`. Never switch motors back to `RUN_USING_ENCODER`.
   - Never divide PID feedback by cached 250 ms SDK battery voltage — fast `50 ms` raw voltage compensation on **feedforward only** is already built into `FsaShooter`.
5. **Respect safety defaults (`ballDetectionEnabled = true`, `faultAutoRepairEnabled = false`):**
   - Keep `ballDetectionEnabled = true` (default ON).
   - Keep `faultAutoRepairEnabled = false` (default OFF). Wire `shooter.isFaultConfirmed()` to gamepad rumble + Driver Station telemetry first; only enable `setFaultAutoRepairEnabled(true)` or a driver button calling `shooter.enableFaultRepairNow()` after bench testing.
6. **Keep `/sdcard/FIRST/tunar/shooter_tunar.json` strictly numeric Tunar gains:**
   - Never store field coordinates, alliance state, OpMode flags, or game logic inside `shooter_tunar.json`.
7. **Desktop JUnit tests outside Android SDK (`org.json`) & Zero-Gradle verification:**
   - `FsaShooter.java` imports `org.json.JSONObject`, which is bundled in Android / FTC SDK on the Control Hub, **not** in the standard desktop JDK. If you write desktop JUnit tests against `FsaShooter`, add `org.json:json` (e.g., `testImplementation 'org.json:json:20240303'`) to the test classpath.
   - To verify changes locally in this repo with zero Gradle setup, run `./shooter/tests/run_java_tests.sh` (`26/26` assertions) and `./shot-engine/tests/run_shot_engine_tests.sh`.
8. **Pre-flight safety reminders:**
   - Remind the team to run Stage 0 (`MOTOR`) with **no balls loaded** to verify motor directions and encoder sign before loading game elements.

---

## 4. Adapting `turret/` and `shot-engine/`

- **Turret (`turret/java/` — REFERENCE ONLY, NOT DROP-IN):**
  - `Turret.java`, `TurretTunarCore.java`, and `TurretTunar.java` are Team #25577 TeamCode references built specifically for **continuous-rotation (CR) servos** (stiction cliff, asymmetric rational FF, `74–78 ms` dead time, `83.6 ms` coast braking, `±1.88°` HOLD deadband) and import ZAĞANOS-specific classes (`RobotConstants`, `Hubs`, `Tele`, `Settings`, `Commands`, `TurretSwitch`, etc.).
  - **CRITICAL SAFETY GUARDRAIL:** **NEVER run `TurretTunarCore` (or `TurretTunar`) before setting the team's physical soft stops** (`Turret.minDeg`/`maxDeg` and `TurretTunarCore`'s `RUN_END`, `HOLD_MAX`, `ABORT_DEG`, `START`). Its defaults sweep **`±180°`** (`±190°` abort) at up to `1.0` power and will rip cables or smash hard stops on a constrained turret!
  - **Geared DC / brushless turrets:** Do **NOT** copy CR-servo stiction or rational-FF workarounds — use standard DC velocity/position control with `-ω_robot` chassis angular-rate feedforward and software limits.
- **3D RK4 Shot Engine (`shot-engine/java/` vs `shot-engine/reference/`):**
  - All 3 files in `shot-engine/java/` (`ShotTableM7.java`, `ShotTableGen.java`, `BucketShotSolver.java` — package `org.firstinspires.ftc.teamcode.aim`) are **100% pure Java 8** (zero FTC SDK / TeamCode dependencies). Load tables on-robot via `ShotTableM7 table = ShotTableM7.loadFromResource("/m7_shot_table.bin")`, `load(InputStream)`, or `loadFromFile(File)`, then call instance methods `table.solveStationary(...)` / `table.solveMoving(...)`.
  - `shot-engine/reference/` (`ShotPhysics.java`, `ShotTableM7Builder.java`, `AimSolver.java`, `FieldGeom.java`) is **Team #25577 reference code only** (requires FTC SDK / Pedro Pathing / `RobotConstants`).
  - Compile & run the generator with `javac --release 8 -d /tmp/shot_gen shot-engine/java/*.java` and `java -cp /tmp/shot_gen org.firstinspires.ftc.teamcode.aim.ShotTableGen ...`.
  - Always orient normalized adjustable hoods so **`thetaSlopeDeg < 0`** (larger `hood` = flatter angle for longer shots; invert servo output in the hood wrapper if physically reversed). For fixed-hood launchers, pass `--hood-steps 1 --hood-min <deg>` (auto-indexed in degrees when `> 1.5`) or `--hood-steps 1 --theta0 <deg> --thetaSlope 0`.
  - Never deploy ZAĞANOS's `m7_shot_table.bin` on another robot — calibrate at 5–6 distances and regenerate with `ShotTableGen`.
