# FTC #25577 ZAĞANOS — Drop-In Flywheel Control, Tunars & 3D RK4 Shot Engine

Drop-in dead-time flywheel control (`FsaShooter` + `ShooterTunar` + optional `BallTunar`), CR-servo turret reference (`Turret` + `TurretTunar`), standalone 3D RK4 physics shot engine (`ShotTableM7` + `ShotTableGen`), calibrated Python simulators, and real tournament telemetry from **FTC Team #25577 ZAĞANOS**.

> *Why **Tunar**? Named after our lead, Tuna.*
>
> **Live Interactive Charts & Guides:**
> [Shooter Control & Sim Lab](https://boobuzz.tunapro.xyz/docs/shooter/) ·
> [CR-Servo Turret](https://boobuzz.tunapro.xyz/docs/turret/) ·
> [3D RK4 Ballistics](https://boobuzz.tunapro.xyz/docs/ballistics/) ·
> [Telemetry Dashboard](https://boobuzz.tunapro.xyz/docs/dash/)

---

## 3-Step Quick Start (Flywheel — Zero Dependencies)

Everything in [`shooter/dropin/`](shooter/dropin/) compiles cleanly with **0 warnings against FTC SDK 12.0.0** and has zero third-party dependencies.

### Step 1 — Copy 2 files into `TeamCode` & set your hardware constants
Copy into your `TeamCode` package:
- [`shooter/dropin/FsaShooter.java`](shooter/dropin/FsaShooter.java)
- [`shooter/dropin/ShooterTunarOpMode.java`](shooter/dropin/ShooterTunarOpMode.java)

Edit the hardware constants at the top of `ShooterTunarOpMode.java`:
- `MOTOR_1_NAME`, `MOTOR_2_NAME` (set `""` for a 1-motor shooter)
- `MOTOR_1_REVERSE`, `MOTOR_2_REVERSE`
- `ENCODER_PORT_NAME` — leave `""` if your encoder is plugged into `MOTOR_1_NAME` (default); otherwise set the motor port name where your encoder is wired
- `ENCODER_REVERSE` — flip if the encoder reads negative when the flywheel spins forward
- `TICKS_PER_REV` and `GEAR_RATIO` (`wheelRevs / encoderRevs` — see table below)
- `WORKING_RPM_MIN`, `WORKING_RPM_MAX`, `OUTPUT_JSON_PATH`

### Step 2 — Run **Shooter Tunar** once (~60 s, no balls or feeder needed!)
Select **Shooter Tunar** on the Driver Station and press **A**.

It automatically checks motor wiring & encoder polarity (`MOTOR`), finds breakaway & linear feedforward `kS, kV` (`FF`), identifies dead time `L`, acceleration gain `b0`, and coast time `τ` (`PLANT`), measures real encoder noise (`NOISE`), and runs a live drop-recovery shootout (`VALIDATE`). On completion it:
- Auto-saves `/sdcard/FIRST/tunar/shooter_tunar.json`
- Prints your full `FsaShooter.Config` values on the Driver Station

### Step 3 — Drop `FsaShooter` into TeleOp / Auto

> **Mandatory:** Enable `LynxModule.BulkCachingMode.AUTO` in `init()`. If your robot uses `BulkCachingMode.MANUAL`, you **must** call `hub.clearBulkCache()` once at the top of every `loop()` — otherwise `FsaShooter` reads frozen encoder velocities and oscillates.
>
> **Important:** `GEAR_RATIO`, `ENCODER_REVERSE`, `TICKS_PER_REV`, and the encoder port **must match identically** between `ShooterTunarOpMode` and your TeleOp/Auto!

**Option A — Auto-load JSON (recommended):**
```java
import com.qualcomm.hardware.lynx.LynxModule;

// Inside init():
for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
    hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
}
// NOTE: If you use BulkCachingMode.MANUAL instead, call hub.clearBulkCache() once per loop()!

DcMotorEx m1 = hardwareMap.get(DcMotorEx.class, MOTOR_1_NAME);
DcMotorEx m2 = hardwareMap.get(DcMotorEx.class, MOTOR_2_NAME); // omit for 1-motor shooter
// If encoder is on a separate port (ENCODER_PORT_NAME != ""), pass it as the 3rd arg:
// DcMotorEx enc = hardwareMap.get(DcMotorEx.class, ENCODER_PORT_NAME);
VoltageSensor vs = FsaShooter.selectVoltageSensor(hardwareMap);

FsaShooter shooter = new FsaShooter(m1, m2, TICKS_PER_REV, vs)
        // Or with separate encoder port: new FsaShooter(m1, m2, enc, TICKS_PER_REV, vs)
        .setVoltageSensors(hardwareMap.voltageSensor)
        .setDirections(MOTOR_1_REVERSE, MOTOR_2_REVERSE)
        .setGearRatio(GEAR_RATIO)             // MUST match ShooterTunarOpMode
        .setEncoderReversed(ENCODER_REVERSE)  // MUST match ShooterTunarOpMode
        .loadJson(); // loads /sdcard/FIRST/tunar/shooter_tunar.json

// Inside loop():
shooter.setTargetRpm(1400);
shooter.update();
```

**Option B — Hardcoded `FsaShooter.Config` (without JSON — pass ALL measured fields!):**
```java
FsaShooter.Config cfg = new FsaShooter.Config();
cfg.kS = ...;
cfg.kV = ...;
cfg.kP = ...;
cfg.kI = ...;
cfg.kQ = ...;
cfg.deadTimeSec = ...;
cfg.plantAccel = ...;       // b0 (RPM/s per 12V-equivalent unit)
cfg.coastTauSec = ...;      // measured coast-down tau (s)
cfg.noiseStdRpm = ...;      // measured raw encoder noise (RPM) — required by HMM detector
// Leave cfg.expectedBallDropRpm = 0.0 to use the physics 0.024 * b0 auto-estimate

FsaShooter shooter = new FsaShooter(m1, m2, TICKS_PER_REV, vs)
        .setVoltageSensors(hardwareMap.voltageSensor)
        .setDirections(MOTOR_1_REVERSE, MOTOR_2_REVERSE)
        .setGearRatio(GEAR_RATIO)
        .setEncoderReversed(ENCODER_REVERSE)
        .setConfig(cfg);
// Optional manual ball profile override: .setBallProfile(dropRpm, durationSec) or .setBallProfile(dropRpm, durationSec, calibRpm)
```

### Optional Verification / Fine-Tuning — **Ball Tunar** (`BallTunarOpMode.java`)
You do **not** need `BallTunarOpMode` to get fast, low-overshoot burst recovery: `FsaShooter` uses causal **`DelayAligned_DuBall`** WriteStamp attenuation + a physics-based inertia estimate **`0.024 * b0`** (`Δω = ΔL / J ∝ b0`, clamped to `[45, 260] RPM`), which works across heavy steel, ZAĞANOS, light Stealth, 20 Hz, and 100 Hz flywheels **out of the box**.

If you want to verify or fine-tune for unusual projectiles (very heavy/squishy game elements), optionally copy [`shooter/dropin/BallTunarOpMode.java`](shooter/dropin/BallTunarOpMode.java) and fire 3–5 shots (feeder motor/CRServo or hand-feed with `FEEDER_NAME = ""`). It measures your exact ball RPM drop & contact duration and updates `shooter_tunar.json` in place without touching your `ShooterTunar` gains.

---

## `TICKS_PER_REV` & `GEAR_RATIO` Quick Reference

`FsaShooter` computes flywheel speed as:
```
wheel_RPM = (encoder_ticks_per_sec / TICKS_PER_REV) * 60.0 * GEAR_RATIO
```
where `GEAR_RATIO = wheel_revs / encoder_revs` (`1.0` when the encoder spins 1:1 with the flywheel).

| Encoder / Motor Shaft Setup | `TICKS_PER_REV` | Typical `GEAR_RATIO` |
|---|---:|---|
| **REV Through Bore** (mounted on flywheel or encoder shaft) | `8192.0` | `1.0` (if on flywheel shaft) or `encTeeth / wheelTeeth` |
| **goBILDA 5202 / 5203 Yellow Jacket** (bare 1:1 motor shaft, e.g. 6000 RPM) | `28.0` | `motorPulleyTeeth / wheelPulleyTeeth` (e.g. `24.0 / 36.0 = 0.6667`) |
| **NeveRest** (bare 1:1 motor shaft) | `28.0` | `motorPulleyTeeth / wheelPulleyTeeth` |
| **Cypher / Mag Encoder** (1:1 on shaft) | `2048.0` | `1.0` (on flywheel) or `encTeeth / wheelTeeth` |
| **Geared motor output shaft** (e.g. goBILDA 3.7:1 = `103.8`, 5.2:1 = `145.1`; NeveRest 3.7:1 = `103.6`) | `bare_CPR × internal_ratio` | `outputPulleyTeeth / wheelPulleyTeeth` (or `1.0` if direct-drive on gearbox output) |

---

## 5-Robot Cross-Portability Summary (`DelayAligned_DuBall`, Zero `BallTunar`)

Verified across 5 completely different FTC flywheel archetypes (`N = 30` four-ball bursts @ `220 ms` spacing + `60 s` calm run, calibrated 1 ms plant, **out of the box with ZERO `BallTunar` shots**):

| Robot Archetype | Plant (`b0`, Target, Loop) | `Baseline_FSA` Rec / Overshoot | **`DelayAligned_DuBall`** Rec / Overshoot | `DelayAligned` B2 Err | `DelayAligned` Calm PowStd / FP | `Oracle` Ceiling Rec / Overshoot |
|---|---|---:|---:|---:|---:|---:|
| **`R1 HeavySteel`** | `2200`, `2600 RPM`, `24 ms` | `184.4 ms` / `+4.9 RPM` | **`158.8 ms`** / **`+5.8 RPM`** | `-9.3 RPM` | `0.0415` / `0.08%` | `108.9 ms` / `+6.2 RPM` |
| **`R2 ZAĞANOS`** | `4463`, `1403 RPM`, `24 ms` | `219.0 ms` / `+3.3 RPM` | **`165.0 ms`** / **`+4.4 RPM`** | `-12.2 RPM` | `0.0299` / `0.12%` | `147.9 ms` / `+6.1 RPM` |
| **`R3 LightStealth`** | `7800`, `2200 RPM`, `24 ms` | `222.7 ms` / `+6.8 RPM` | **`219.0 ms`** / **`+22.1 RPM`** | `-34.3 RPM` | `0.0224` / `0.04%` | `197.3 ms` / `+21.4 RPM` |
| **`R4 20 Hz`** | `4000`, `1500 RPM`, `50 ms` | `222.5 ms` / `+3.1 RPM` | **`207.3 ms`** / **`+12.6 RPM`** | `-17.3 RPM` | `0.0354` / `0.35%` | `152.6 ms` / `+10.1 RPM` |
| **`R5 100 Hz`** | `4800`, `1800 RPM`, `10 ms` (`2×` noise) | `220.0 ms` / `+2.9 RPM` | **`192.4 ms`** / **`+4.6 RPM`** | `-18.0 RPM` | `0.0309` / `0.21%` | `129.8 ms` / `+5.4 RPM` |

> **Why `DelayAligned_DuBall` + `0.024 * b0` beats fixed-alpha heuristics:** It stamps only the past ring-buffer commands at age `[L_plant, L_plant + dt]` that physically collided with the ball, completely eliminating the `+70 RPM` post-exit overshoot seen on light Stealth wheels (`R3`) while keeping calm-flight false positives under `0.35%` from `20 Hz` to `100 Hz`.
>
> **Real-Java 6-Robot Test Suite (`./shooter/tests/run_java_tests.sh`):** The actual [`FsaShooter.java`](shooter/dropin/FsaShooter.java) class also passes **26/26 assertions** across `R1 HeavySteel` (`164.3 ms`), `R2 ZAĞANOS` (`159.3 ms`), `R3 LightStealth` (`198.2 ms`), `R4 SlowLoop 20 Hz` (`189.5 ms`), `R5 FastLoop 100 Hz` (`188.2 ms`), and `R6 EdgeCases` (4500 RPM 8192-CPR 16-bit wrap, 11.0 V low battery, OFF→ON spin-up, 45% torque-loss fault confirm/auto-clear, and 20-field JSON round-trip) with 0 false faults.

**Real Tournament Proof & Honest Lessons:**
- **Real robot:** `167 ms` synthetic recovery vs `479–803 ms` Lambda PI ([`shooter_tuner_11_candidates.csv`](shooter/data/shooter_tuner_11_candidates.csv)); `-0.5` to `-10.7 RPM` mean error across 126 qual shots down to `8.56 V` sag ([`shooter_qual_126_shots.csv`](shooter/data/shooter_qual_126_shots.csv)).
- **Playoff belt-slip solved:** Throwing one belt caused nominal FSA to enter a `5.5 Hz` limit cycle ([`shooter_belt_slip_limit_cycle.csv`](shooter/data/shooter_belt_slip_limit_cycle.csv)); `FsaShooter` includes decoupled `1.0 s` fault confirmation (`isFaultConfirmed()`) + optional online `(uBias, b0Hat)` KeepFSA repair (`faultAutoRepairEnabled = false` by default).

---

## Repository Map (Drop-In vs. Reference)

| Folder | Type | Contents |
|---|---|---|
| [`shooter/dropin/`](shooter/dropin/) | **Standalone Drop-In** | `FsaShooter.java`, `ShooterTunarOpMode.java`, optional `BallTunarOpMode.java` — zero dependencies, FTC SDK 12.0.0 verified (0 warnings) |
| [`shooter/tests/`](shooter/tests/) | **Real-Java Tests** | Zero-Gradle 6-robot & edge-case test suite for `FsaShooter.java` (`run_java_tests.sh`, 26/26 assertions) |
| [`shooter/sim/`](shooter/sim/) & [`shooter/data/`](shooter/data/) | **Research & Data** | 5 calibrated 1 ms Python simulators + 4 competition/Tunar CSVs (`126` qual shots, burst waveforms, belt-slip forensics) |
| [`shooter/reference/`](shooter/reference/) | **TeamCode Reference** | Full ZAĞANOS shooter TeamCode (`Shooter.java`, `ShotDetector.java`, `ShooterTunarCore.java`, `AutoTunarCore.java`, `ShooterTunar.java`) |
| [`turret/`](turret/) | **Reference + Data** | **Reference-only** CR-servo `SMITH_DOB` + asymmetric rational FF + 5-phase `TurretTunar` (`turret/java/`) + 4 CSVs (`0.95–1.23 s` 180° settle, `0.00°–0.05°` overshoot, stall forensics) |
| [`shot-engine/`](shot-engine/) | **Pure Java + Reference** | Standalone pure-Java 8 (`shot-engine/java/`: `ShotTableM7.java`, `ShotTableGen.java`, `BucketShotSolver.java`), verification suite (`shot-engine/tests/`), Team #25577 integration references (`shot-engine/reference/`: `ShotPhysics`, `ShotTableM7Builder`, `AimSolver`, `FieldGeom`), + ZAĞANOS example `m7_shot_table.bin` & calibration CSVs |
| [`docs/`](docs/) | **Technical Reports** | Deep-dive benchmark & ballistics reports ([`control_benchmark_report.md`](docs/control_benchmark_report.md), [`shot_engine_report.md`](docs/shot_engine_report.md)) |
| [`AGENTS.md`](AGENTS.md) | **AI Agent Guide** | Integration rules, bulk-caching, and safety guardrails for LLM coding agents helping FTC teams |

---

## Verify Everything Locally (Zero Gradle Needed)

Requires only a standard JDK (8+) for the Java test suites and Python 3 + `numpy` / `scipy` for the physics simulators:

```bash
./shooter/tests/run_java_tests.sh             # 26/26 assertions on real FsaShooter.java across 6 virtual robots
./shot-engine/tests/run_shot_engine_tests.sh  # Pure Java 8 ShotTableGen + ShotTableM7 + fixed-hood robot
python3 shooter/sim/exp4_cross_robot_portability.py
```

Additional Python research experiments:
```bash
pip install numpy scipy
python3 shooter/sim/exp2_zero_overshoot_and_oracle.py
python3 shooter/sim/exp3_beambreak_sensor.py
```

## License

MIT License — Copyright © 2026 FTC Team #25577 ZAĞANOS. See [`LICENSE`](LICENSE).
