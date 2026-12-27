# FTC #25577 ZAGANOS — Boobuzz Control Stack (Drop-In FTC Modules)

Standalone drop-in **dead-time flywheel control**, **DC / CR-servo cascade-DOB turret control**, **Messi7 3-error robust 3D RK4 ballistics**, and **collision-aware Pinpoint + Limelight 3A EKF localization** from **FTC Team #25577 ZAGANOS**.

> **Engineering Whitepaper:** [**`WHITEPAPER.pdf`**](WHITEPAPER.pdf) ([Markdown overview](WHITEPAPER.md) · [LaTeX source](whitepaper/whitepaper.tex))
>
> **Live Interactive Web Labs (Upload Your Own Tunar CSVs!):**
> [Home](https://boobuzz.tunapro.xyz/) ·
> [Shooter Lab](https://boobuzz.tunapro.xyz/shooter/) ·
> [Turret Lab](https://boobuzz.tunapro.xyz/turret/) ·
> [Messi7 Shot Lab](https://boobuzz.tunapro.xyz/shot/) ·
> [Match Replay](https://boobuzz.tunapro.xyz/matches/) ·
> [Auto Studio](https://boobuzz.tunapro.xyz/auto/) ·
> [Engineering Docs](https://boobuzz.tunapro.xyz/docs/)
>
> *Why **Tunar**? Our automated system-identification and tuning OpModes (`ShooterTunar`, `BallTunar`, `TurretTunar`, `TurretGyroTunar`) are named after our software lead, Tuna.*

---

> **Honest Validation Status (2026-12-27)**
> - **Dec 19 competition-verified baseline:** 6-phase shooter autotuner, FSA+HMM flywheel control, CR-servo turret cascade+DOB, and 3D RK4 ballistics were verified in December 19 competition matches.
> - **As of 2026-12-27 (Hardware-Untested):** The December 24–27 upgrades (`RecoveryFSA` default-ON & spin-up/moderate-deficit `pBall` fixes, `FsaTurretCore` C1 `Linear-Sqrt` + `TurretFfModel` BIC + `1.0 s` DOB alert, `Messi7` 3-error robust table, `AdaptiveEkf` localizer, Total Recovery `Simple PIDF`, and Tunar Stage 5 `FAULT_TEST` stages) have **NOT yet been tested on physical hardware** — they are currently validated on recorded competition replays and deterministic desk simulations while we wait for our new robot build.

---

## Four Standalone Modules (Pick Any One or All Four)

Every module has **zero cross-module dependencies** and compiles cleanly against **FTC SDK 12.0.0** (and **Pedro Pathing 3.0.2** for `EkfLocalizer`) with **0 warnings**.

| Module | Quickstart Guide | Drop-In Files | Automated Tunar / Tool | Desk Suite |
|---|---|---|---|---:|
| **Flywheel Control** | [`shooter/README.md`](shooter/README.md) | `FsaShooterCore`, `FsaShooter`, `ShooterTunarOpMode`, `BallTunarOpMode` | 2-stage **ShooterTunar** (~60 s, no balls) + optional **BallTunar** | **42/42 PASS** |
| **Turret Control** | [`turret/README.md`](turret/README.md) | `TurretFfModel`, `FsaTurretCore`, `FsaTurret`, `TurretTunarOpMode`, `TurretGyroTunarOpMode` | 2-stage **TurretTunar** (DC or CR servo) + optional **TurretGyroTunar** | **50/50 PASS** |
| **3D Ballistics (`Messi7`)** | [`shot-engine/README.md`](shot-engine/README.md) | `ShotEngine`, `ShotTableM7`, `Messi7Engine`, `Messi7TableGen` | Pure-Java CLI `Messi7TableGen` builds `messi7_shot_table.bin` in ~1.4 s | **16/16 PASS** |
| **Vision-Inertial Localizer** | [`localizer/README.md`](localizer/README.md) | `PoseGuard`, `AdaptiveEkf`, `LimelightPose`, `EkfLocalizer` | Drop-in Pedro Pathing 3 `Localizer` (`ekfEnabled` live A/B toggle) | **19/19 PASS** |

---

## 5-Minute Workflow: Tune on Your Robot, Compare in Browser Labs

1. **Drop in a module** from `shooter/dropin/`, `turret/dropin/`, `shot-engine/java/`, or `localizer/java/` into your `TeamCode` package and set your motor/encoder/safety constants at the top of the Tunar OpMode.
2. **Run the 2-Stage Tunar** on the Control Hub:
   - **Shooter:** Run `ShooterTunarOpMode` (~60 s, no balls needed) -> writes `/sdcard/FIRST/tunar/shooter_tunar.json` + diagnostic CSVs (including Stage 5 in-memory sabotaged-FF `FAULT_TEST`: `RecoveryFSA` vs `Simple PIDF`). Optionally refine ball drop/duration with `BallTunarOpMode`.
   - **Turret:** Set `SAFE_SWEEP_BOUND_DEG` and `HARD_ABORT_BOUND_DEG` inside your cable stops first, then run `TurretTunarOpMode` -> writes `/sdcard/FIRST/tunar/turret_tunar.json` + CSVs (including Stage 5 `FAULT_TEST`: `Cascade+DOB` vs `Simple Pos PIDF`). Optionally run `TurretGyroTunarOpMode` for flywheel gyro-coupling.
3. **Upload your CSVs to our live web labs** to inspect plant identification and compare algorithms on your own robot's measured dynamics:
   - Shooter CSVs -> [`boobuzz.tunapro.xyz/shooter/`](https://boobuzz.tunapro.xyz/shooter/)
   - Turret CSVs -> [`boobuzz.tunapro.xyz/turret/`](https://boobuzz.tunapro.xyz/turret/)
   - Ballistics calibration CSVs -> [`boobuzz.tunapro.xyz/shot/`](https://boobuzz.tunapro.xyz/shot/)
4. **Load the saved JSON in TeleOp / Auto** (`shooter.loadJson()`, `turret.loadJson()`) and wire a driver button to Total Recovery (`setSimplePidfMode(true)`) if you ever want a zero-model emergency fallback.

---

## Mandatory Hardware Rules (Read First!)

- **Enable `LynxModule.BulkCachingMode.AUTO`** in `init()` (or call `hub.clearBulkCache()` once per `loop()` in `MANUAL` mode). Frozen encoder reads break dead-time predictors.
- **Skip REV Servo Hubs for voltage sensing:** Always use `FsaShooter.selectVoltageSensor(hardwareMap)` / `FsaTurret.selectVoltageSensor(hardwareMap)`.
- **Set turret cable limits BEFORE running `TurretTunarOpMode`:** Never run a turret sweep until `SAFE_SWEEP_BOUND_DEG` and `HARD_ABORT_BOUND_DEG` are verified inside your physical hard stops and hood clearance.
- **Never copy ZAGANOS's JSON gains or `messi7_shot_table.bin`** onto another robot — always run the Tunars and `Messi7TableGen` for your own hardware.
- Using an AI coding assistant? Point it at [`AGENTS.md`](AGENTS.md) for the full integration checklist.

---

## Verify All 4 Modules Locally (Zero Gradle Needed)

Requires only a standard JDK (8+):

```bash
./shooter/tests/run_java_tests.sh             # 42/42 PASS — FsaShooterCore (FSA+HMM+RecoveryFSA+Simple PIDF)
./turret/tests/run_turret_tests.sh            # 50/50 PASS — TurretFfModel + FsaTurretCore (1 kHz DC & CR)
./shot-engine/tests/run_shot_engine_tests.sh  # 16/16 PASS — Messi7TableGen + Messi7Engine + 3-error MC
./localizer/tests/run_localizer_tests.sh      # 19/19 PASS — PoseGuard + AdaptiveEkf (3-ch Q, 4-factor R)
```

Optional Python flywheel simulator experiments (requires `numpy`, `scipy`):
```bash
python3 shooter/sim/exp4_cross_robot_portability.py
python3 shooter/sim/exp2_zero_overshoot_and_oracle.py
```

## License

MIT License — Copyright (c) 2026 FTC Team #25577 ZAGANOS. See [`LICENSE`](LICENSE).
