# FTC #25577 ZAĞANOS — Drop-In Flywheel Control, Tunars & 3D RK4 Shot Engine

Drop-in dead-time flywheel control (`FsaShooter` + `ShooterTunar` + `BallTunar`), CR-servo turret (`Turret` + `TurretTunar`), 3D RK4 physics shot engine (`ShotTableM7`), calibrated Python simulators, and real tournament telemetry from **FTC Team #25577 ZAĞANOS**.

> *Why **Tunar**? Named after our lead, Tuna.*
>
> **Live Interactive Charts & Guides:**
> [Shooter Control & Sim Lab](https://boobuzz.tunapro.xyz/docs/shooter/) ·
> [CR-Servo Turret](https://boobuzz.tunapro.xyz/docs/turret/) ·
> [3D RK4 Ballistics](https://boobuzz.tunapro.xyz/docs/ballistics/) ·
> [Telemetry Dashboard](https://boobuzz.tunapro.xyz/docs/dash/)

---

## 3-Minute Quick Start (Flywheel — Zero Dependencies)

Everything in [`shooter/dropin/`](shooter/dropin/) compiles cleanly with **0 warnings against FTC SDK 12.0.0** and has zero third-party dependencies.

### Step 1 — Copy 2 files into your `TeamCode`
- [`shooter/dropin/FsaShooter.java`](shooter/dropin/FsaShooter.java)
- [`shooter/dropin/ShooterTunarOpMode.java`](shooter/dropin/ShooterTunarOpMode.java)

### Step 2 — Run **Shooter Tunar** (~60 s, no balls or feeder needed)
Edit the 8 constants at the top of `ShooterTunarOpMode.java` (`MOTOR_1_NAME`, `MOTOR_2_NAME` [set `""` for 1 motor], `MOTOR_1_REVERSE`, `MOTOR_2_REVERSE`, `TICKS_PER_REV`, `WORKING_RPM_MIN/MAX`, `OUTPUT_JSON_PATH`), select **Shooter Tunar** on the Driver Station, and press **A**.

It automatically checks motor direction/wiring (`MOTOR`), fits feedforward (`FF`), identifies dead time `L` and acceleration gain `b0` (`PLANT`), measures real encoder noise (`NOISE`), and runs a live drop-recovery shootout (`VALIDATE`). On completion it:
- Auto-saves `/sdcard/FIRST/tunar/shooter_tunar.json`
- Prints a 1-line copy-paste `shooter.setGains(...)` call on the Driver Station

### Step 3 — Paste 3 lines into TeleOp / Auto

**Option A — Auto-load JSON (recommended):**
```java
FsaShooter shooter = new FsaShooter(m1, m2, 28.0, voltageSensor) // omit m2 for 1 motor
        .setDirections(false, true)
        .loadJson(); // reads /sdcard/FIRST/tunar/shooter_tunar.json

// Inside loop():
shooter.setTargetRpm(1400);
shooter.update();
```

**Option B — Manual 1-line gains (printed by Shooter Tunar):**
```java
FsaShooter shooter = new FsaShooter(m1, m2, 28.0, voltageSensor)
        .setDirections(false, true)
        .setGains(kS, kV, kP, kI, kQ, deadTimeSec, plantAccel); // paste from Driver Station

// Inside loop():
shooter.setTargetRpm(1400);
shooter.update();
```

### Step 4 *(Optional)* — Run **Ball Tunar** (3–5 shots)
Copy [`shooter/dropin/BallTunarOpMode.java`](shooter/dropin/BallTunarOpMode.java) and fire 3–5 shots (via feeder motor/CRServo or hand-feeding with `FEEDER_MOTOR_NAME = ""`). It measures your flywheel's exact ball RPM drop & contact duration and updates `/sdcard/FIRST/tunar/shooter_tunar.json` in place while preserving all `ShooterTunar` gains.

*Skip Step 4 if you want — `FsaShooter` works out of the box using automatic `8%` drop scaling (`0.08 * targetRpm`) plus your measured `noiseStdRpm`.*

---

## Repository Map (Drop-In vs. Reference)

| Folder | Type | Contents |
|---|---|---|
| [`shooter/dropin/`](shooter/dropin/) | **Standalone Drop-In** | `FsaShooter.java`, `ShooterTunarOpMode.java`, `BallTunarOpMode.java` — zero dependencies, FTC SDK 12.0.0 verified (0 warnings) |
| [`shooter/sim/`](shooter/sim/) & [`shooter/data/`](shooter/data/) | **Research & Data** | 4 calibrated 1 ms Python simulators + 4 competition/Tunar CSVs (`126` qual shots, burst waveforms, belt-slip forensics) |
| [`shooter/reference/`](shooter/reference/) | **TeamCode Reference** | Full ZAĞANOS shooter TeamCode (`Shooter.java`, `ShotDetector.java`, `ShooterTunarCore.java`, `AutoTunarCore.java`, `ShooterTunar.java`) |
| [`turret/`](turret/) | **Reference + Data** | CR-servo `SMITH_DOB` + asymmetric rational FF + 5-phase `TurretTunar` reference (`turret/java/`) + 4 CSVs (`0.95–1.23 s` 180° settle, `0.00°–0.05°` overshoot, stall forensics) |
| [`shot-engine/`](shot-engine/) | **Pure Java + Reference** | Standalone pure-Java `ShotTableM7.java` + `ShotTableGen.java` + reference `ShotPhysics`, `ShotTableM7Builder`, `BucketShotSolver`, `AimSolver`, `FieldGeom` + `m7_shot_table.bin` (`32,760` cells, `<0.5 in`) + 3 CSVs |
| [`docs/`](docs/) | **Technical Reports** | Deep-dive benchmark & ballistics reports ([`control_benchmark_report.md`](docs/control_benchmark_report.md), [`shot_engine_report.md`](docs/shot_engine_report.md)) |
| [`AGENTS.md`](AGENTS.md) | **AI Agent Guide** | Integration rules and safety checklist for LLM coding agents helping FTC teams |

---

## Flywheel Benchmark Snapshot

Calibrated 1 ms continuous-time flywheel plant matching real tournament 4-ball bursts (`205 ms` spacing @ `1403 RPM`, `N = 40`, [`shooter/sim/exp3_beambreak_results.json`](shooter/sim/exp3_beambreak_results.json)):

| Controller | Full Recovery (med) | Calm True Jitter (`σ`) | Ball-2 Signed Error | Notes |
|---|---:|---:|---:|---|
| `SIMC_PI` | `306.0 ms` | `±5.1 RPM` | `-67.0 RPM` | Only `56.9%` of shots inside safe window |
| `Baseline_FSA` | `233.1 ms` | `±14.4 RPM` | `-30.4 RPM` | Deployed in tournament; `0.231` calm power chatter |
| **`HMM WriteStamp FSA`** (`FsaShooter`) | **`197.5 ms`** | **`±5.0 RPM`** | **`-3.1 RPM`** | **7× quieter** (`0.033` chatter), `+6.5 RPM` overshoot, `100%` in window |
| `Oracle` (known ball torque) | `189.3 ms` | `±5.2 RPM` | `-12.4 RPM` | Physical lower bound without upstream pre-trigger |

> **Upstream Sensor Bonus (40 ms Beam-Break / ToF):** Pre-triggering 40 ms before flywheel contact cuts full recovery to **`160.8 ms`** (`109.6 RPM` max drop vs `166.0 RPM` sensorless) with `+7.1 RPM` overshoot. A `0 ms` impact-instant sensor scores `198.6 ms` — confirming sensorless `HMM WriteStamp` already matches an impact-instant sensor.

**Real Tournament Proof & Honest Lessons:**
- **Real robot:** `167 ms` synthetic recovery vs `479–803 ms` Lambda PI ([`shooter_tuner_11_candidates.csv`](shooter/data/shooter_tuner_11_candidates.csv)); `-0.5` to `-10.7 RPM` mean error across 126 qual shots down to `8.56 V` sag ([`shooter_qual_126_shots.csv`](shooter/data/shooter_qual_126_shots.csv)).
- **Playoff belt-slip solved:** Throwing one belt caused nominal FSA to enter a `5.5 Hz` limit cycle ([`shooter_belt_slip_limit_cycle.csv`](shooter/data/shooter_belt_slip_limit_cycle.csv)); `FsaShooter` includes decoupled `1.0 s` fault confirmation + optional online `(uBias, b0Hat)` KeepFSA repair.

---

## Adapting to Different Robots (Pitfalls Already Handled)

- **Heavy vs. light flywheels:** Run optional `BallTunarOpMode` to measure your exact RPM drop & contact duration — or skip it and rely on automatic `0.08 * targetRpm` scaling + your `ShooterTunar`-measured `noiseStdRpm`.
- **1-motor vs. 2-motor, CPR & gear ratios:** Set `MOTOR_2_NAME = ""` for single-motor shooters. Stage 0 (`MOTOR`) verifies motor polarity and `m2/m1` health ratio before spinning up; Stage 1 (`FF`) auto-probes breakaway starting from `u = 0.10`. Supports arbitrary `TICKS_PER_REV`, `setGearRatio(...)`, and automatic 16-bit REV Hub velocity wrap-around expansion.
- **Any loop rate (`20 Hz` – `120 Hz`):** Both the FSA dead-time ring buffer and the 10-state `HMM_Duration` ball/fault detector are strictly time-indexed (`dt`-invariant).
- **`RUN_WITHOUT_ENCODER` & 50 ms raw voltage comp:** Enforced automatically by `FsaShooter`. Battery voltage is polled raw every `50 ms` and applied to **feedforward only** (never divides PI feedback by lagging 250 ms cached SDK voltage).
- **Safe fault-repair philosophy:** `faultAutoRepairEnabled` is **`false` by default**. When a belt slips or motor drops for `1.0 s`, `shooter.isFaultConfirmed()` trips so you can alert the driver (gamepad rumble / DS telemetry) without surprising them mid-match — and optionally engage repair via `shooter.enableFaultRepairNow()` or `setFaultAutoRepairEnabled(true)` after bench testing.

---

## Running the Python Research Simulators

```bash
pip install numpy scipy
python3 shooter/sim/exp2_zero_overshoot_and_oracle.py
python3 shooter/sim/exp3_beambreak_sensor.py
```

## License

MIT License — Copyright © 2026 FTC Team #25577 ZAĞANOS. See [`LICENSE`](LICENSE).
