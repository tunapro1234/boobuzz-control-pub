# AGENTS.md — AI Coding Agent Integration Guide

Instructions for LLM coding agents helping another FTC team integrate `boobuzz-control-pub` into their `TeamCode`.

---

## 1. Terminology
- Always call the automated tuning OpModes **Tunar** (`ShooterTunar`, `BallTunar`, `TurretTunar` — named after ZAĞANOS lead Tuna).
- Always preserve the **Tunar** spelling across class names, OpMode names, prose, comments, and JSON paths (`/sdcard/FIRST/tunar/shooter_tunar.json`) — never respell it with an `e`.

---

## 2. Default Integration Path (Gall's Law — Keep It Simple!)
- **Start ONLY with [`shooter/dropin/`](shooter/dropin/):**
  1. `FsaShooter.java`
  2. `ShooterTunarOpMode.java`
  3. *(Optional)* `BallTunarOpMode.java`
- **Do NOT copy [`shooter/reference/`](shooter/reference/)** unless the user explicitly asks to study ZAĞANOS's full TeamCode.
- **Do NOT over-engineer:** Never invent extra wrapper layers, factories, subsystems-of-subsystems, or custom config/dashboard frameworks around `FsaShooter`. Instantiate `FsaShooter` directly, call `.loadJson()` (or `.setGains(...)`), call `setTargetRpm(...)`, and call `update()` once per loop.

---

## 3. Mandatory Hardware & Safety Checklist

Before writing or editing a team's `TeamCode`, verify every item below:

1. **Ask the user for exact hardware details first:**
   - Motor hardwareMap names (1 motor or 2 motors — pass `null` / `""` for 1-motor shooters)
   - Motor polarity (`MOTOR_1_REVERSE`, `MOTOR_2_REVERSE`)
   - Encoder `TICKS_PER_REV` (e.g., `28.0` goBILDA 5203 / Yellow Jacket, `2048.0` Cypher, `8192.0` REV Through Bore) and gear ratio (`setGearRatio(wheelPerEncoder)` if encoder is not 1:1 with flywheel)
   - Working RPM range (`WORKING_RPM_MIN`, `WORKING_RPM_MAX`)
2. **NEVER copy ZAĞANOS gains onto another robot:**
   - Do NOT hardcode ZAĞANOS's `kS`, `kV`, `b0` (`plantAccel`), `deadTimeSec`, or `expectedBallDropRpm`.
   - Always have the team run `ShooterTunarOpMode` on their own robot first.
3. **NEVER switch `FsaShooter` motors back to `RUN_USING_ENCODER`:**
   - `FsaShooter` enforces `RUN_WITHOUT_ENCODER` + `ZeroPowerBehavior.FLOAT`. Switching to `RUN_USING_ENCODER` breaks open-loop feedforward and the FSA dead-time predictor.
4. **NEVER divide PID feedback by cached 250 ms SDK battery voltage:**
   - Fast `50 ms` raw voltage compensation applied to **feedforward only** is already built into `FsaShooter`. Do not add external voltage scaling on top.
5. **Respect feature defaults (`ballDetectionEnabled = true`, `faultAutoRepairEnabled = false`):**
   - Keep `ballDetectionEnabled = true` (default ON).
   - Keep `faultAutoRepairEnabled = false` (default OFF). Wire `shooter.isFaultConfirmed()` to gamepad rumble + Driver Station telemetry alert first. Only enable `setFaultAutoRepairEnabled(true)` or a manual driver button calling `shooter.enableFaultRepairNow()` after hardware verification.
6. **Keep `/sdcard/FIRST/tunar/shooter_tunar.json` strictly numeric Tunar gains:**
   - NEVER store field coordinates, alliance state, OpMode flags, or team-specific game logic inside `shooter_tunar.json`.
7. **Pre-flight safety & ball dynamics reminders:**
   - Remind the team to run Stage 0 (`MOTOR`) with **no balls loaded** to verify motor directions and wiring before touching balls.
   - Warn that ball-impact drop varies strongly with flywheel inertia and compression: `FsaShooter` works out of the box via `0.08 * targetRpm`, and teams with very heavy or very light flywheels should run `BallTunarOpMode` (3–5 shots) to measure their exact `expectedBallDropRpm` and `ballDurationSec`.

---

## 4. Adapting `turret/` and `shot-engine/`

- **Turret (`turret/java/`):**
  - ZAĞANOS's `Turret.java` and `TurretTunarCore.java` are reference TeamCode built specifically for **continuous-rotation (CR) servos** (severe stiction cliff, `+`/`-` asymmetric rational feedforward, `74–78 ms` dead time, `83.6 ms` coast braking, and `±1.88°` HOLD deadband).
  - **If the user's robot uses a geared DC or brushless motor turret:** Do **NOT** copy the CR-servo stiction cliff or rational-FF workarounds — use standard DC velocity/position control (with chassis angular-rate feedforward `-ω_robot` and software limits).
- **3D RK4 Shot Engine (`shot-engine/java/`):**
  - `ShotTableM7.java` and `ShotTableGen.java` are **100% pure Java** (zero FTC SDK or TeamCode dependencies). The other Java files in `shot-engine/java/` are TeamCode references.
  - **To adapt to a new FTC/FRC game or launcher:** Edit target height, opening width/tilt (`FieldGeom` constants), projectile mass & quadratic drag `c_d`, run a 6-distance empirical calibration (~30–60 min), and regenerate `m7_shot_table.bin` with `ShotTableGen.java`.
