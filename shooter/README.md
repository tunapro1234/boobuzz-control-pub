# Flywheel Shooter — Drop-In `FsaShooter`, Tunars & Python Sim Lab

Live interactive guide: https://boobuzz.tunapro.xyz/docs/shooter/

---

## 1. 3-Step Drop-In Quick Start (`shooter/dropin/`)

Zero third-party dependencies. Verified **0 warnings against FTC SDK 12.0.0**.

| File | Role | Purpose |
|---|---|---|
| [`FsaShooter.java`](dropin/FsaShooter.java) | **Required** | Self-contained flywheel controller: time-indexed FSA dead-time predictor (`20–120 Hz` `dt`-invariant), `50 ms` raw FF-only voltage comp, 16-bit REV velocity wrap expansion, causal **`DelayAligned_DuBall`** + physics **`0.024 * b0`** 10-state `HMM_Duration` ball detector, and `1.0 s` fault detector (`isFaultConfirmed()`) with optional KeepFSA repair (OFF by default) |
| [`ShooterTunarOpMode.java`](dropin/ShooterTunarOpMode.java) | **Required** | 5-stage on-robot **Shooter Tunar** (~60 s, **no balls or feeder needed**): `MOTOR` → `FF` (auto-breakaway) → `PLANT` (`L`, `b0`, `τ`) → `NOISE` → `VALIDATE` shootout → saves `/sdcard/FIRST/tunar/shooter_tunar.json` + prints full `FsaShooter.Config` |
| [`BallTunarOpMode.java`](dropin/BallTunarOpMode.java) | **Optional** | Optional 3–5 shot verification / fine-tuning **Ball Tunar** (feeder motor/CRServo or hand-feed) to measure exact `expectedBallDropRpm` and `ballDurationSec`, updating JSON in place while preserving all `ShooterTunar` gains |

### Step 1 — Copy 2 files & configure hardware constants
Copy `FsaShooter.java` and `ShooterTunarOpMode.java` into your `TeamCode` package and set the constants at the top of `ShooterTunarOpMode.java`:
- **`MOTOR_1_NAME` / `MOTOR_2_NAME`:** Motor hardwareMap names (set `MOTOR_2_NAME = ""` for a 1-motor shooter).
- **`ENCODER_PORT_NAME`:** By default (`""`), `FsaShooter` reads the encoder plugged into `MOTOR_1_NAME`. If your flywheel encoder is plugged into a different motor port, put that port's hardwareMap name in `ENCODER_PORT_NAME`.
- **`ENCODER_REVERSE`:** Set `true` if raw encoder velocity reads negative while the flywheel spins forward.
- **`TICKS_PER_REV` & `GEAR_RATIO`:** Encoder CPR and `wheelRevs / encoderRevs` ratio (see table below).
- **`MOTOR_1_REVERSE` / `MOTOR_2_REVERSE`**, **`WORKING_RPM_MIN` / `WORKING_RPM_MAX`**, **`OUTPUT_JSON_PATH`**.

### Step 2 — Run `ShooterTunarOpMode` once (no balls needed)
Select **Shooter Tunar** on the Driver Station and press **A**. Stage 0 (`MOTOR`) checks motor polarity and wiring before spinning up. After ~60 s it writes `/sdcard/FIRST/tunar/shooter_tunar.json` and prints your measured `FsaShooter.Config`.

### Step 3 — Integrate `FsaShooter` into TeleOp / Auto

> **Mandatory:** Set `LynxModule.BulkCachingMode.AUTO` in `init()`. If your OpMode uses `BulkCachingMode.MANUAL`, you **must** call `hub.clearBulkCache()` once per `loop()` before `shooter.update()`.
>
> **Critical:** `GEAR_RATIO`, `ENCODER_REVERSE`, `TICKS_PER_REV`, and the encoder port **must match identically** between `ShooterTunarOpMode` and TeleOp/Auto!

**Option A — Auto-load JSON (recommended):**
```java
import com.qualcomm.hardware.lynx.LynxModule;

// Inside init():
for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
    hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
}
// If using BulkCachingMode.MANUAL, call hub.clearBulkCache() at the top of every loop()!

DcMotorEx m1 = hardwareMap.get(DcMotorEx.class, MOTOR_1_NAME);
DcMotorEx m2 = hardwareMap.get(DcMotorEx.class, MOTOR_2_NAME); // omit for 1-motor shooter
// Separate encoder port? DcMotorEx enc = hardwareMap.get(DcMotorEx.class, ENCODER_PORT_NAME);
VoltageSensor vs = FsaShooter.selectVoltageSensor(hardwareMap);

FsaShooter shooter = new FsaShooter(m1, m2, TICKS_PER_REV, vs)
        // Or with separate encoder port: new FsaShooter(m1, m2, enc, TICKS_PER_REV, vs)
        .setVoltageSensors(hardwareMap.voltageSensor)
        .setDirections(MOTOR_1_REVERSE, MOTOR_2_REVERSE)
        .setGearRatio(GEAR_RATIO)             // MUST match ShooterTunarOpMode
        .setEncoderReversed(ENCODER_REVERSE)  // MUST match ShooterTunarOpMode
        .loadJson(); // reads /sdcard/FIRST/tunar/shooter_tunar.json

// Inside loop():
shooter.setTargetRpm(1400);
shooter.update();
```

**Option B — Hardcoded `FsaShooter.Config` (no JSON — pass all measured fields):**
```java
FsaShooter.Config cfg = new FsaShooter.Config();
cfg.kS = ...;
cfg.kV = ...;
cfg.kP = ...;
cfg.kI = ...;
cfg.kQ = ...;
cfg.deadTimeSec = ...;
cfg.plantAccel = ...;       // b0 (RPM/s per 12V-equiv unit)
cfg.coastTauSec = ...;      // coast-down tau (s)
cfg.noiseStdRpm = ...;      // raw encoder noise std (RPM) — needed by HMM ball/fault detector
// Optional from BallTunar (leave expectedBallDropRpm = 0.0 for automatic 0.024 * b0 physics estimate):
// cfg.expectedBallDropRpm = 0.0;
// cfg.ballDurationSec = 0.080;

FsaShooter shooter = new FsaShooter(m1, m2, TICKS_PER_REV, vs)
        .setVoltageSensors(hardwareMap.voltageSensor)
        .setDirections(MOTOR_1_REVERSE, MOTOR_2_REVERSE)
        .setGearRatio(GEAR_RATIO)
        .setEncoderReversed(ENCODER_REVERSE)
        .setConfig(cfg);
// Optional fluent override for BallTunar values:
// .setBallProfile(dropRpm, durationSec) or .setBallProfile(dropRpm, durationSec, calibRpm)
```

### Why `BallTunarOpMode` is Optional
A ball steals roughly fixed angular impulse `ΔL` from the flywheel, so the resulting RPM dip scales with inverse inertia (`Δω = ΔL / J ∝ b0`), not target RPM. `FsaShooter` uses:
1. **Physics inertia auto-drop:** `expectedBallDrop = clip(0.024 * b0, 45, 260) RPM` (automatically right-sized from heavy steel to light Stealth wheels), and
2. **Causal `DelayAligned_DuBall`:** attenuates only the historical ring-buffer entries at age `[L_plant, L_plant + dt]` that physically collided with the ball, preventing post-exit overshoot without needing a hand-tuned `alpha`.

Run `BallTunarOpMode` (3–5 shots) only if you want live shot verification or custom fine-tuning for unusually heavy/compressible projectiles.

### `TICKS_PER_REV` & `GEAR_RATIO` Reference
Formula: `wheel_RPM = (ticks_per_sec / TICKS_PER_REV) * 60.0 * GEAR_RATIO`, where `GEAR_RATIO = wheel_revs / encoder_revs`.

| Encoder / Motor Setup | `TICKS_PER_REV` | `GEAR_RATIO` |
|---|---:|---|
| **REV Through Bore** (on flywheel or encoder shaft) | `8192.0` | `1.0` (on flywheel) or `encTeeth / wheelTeeth` |
| **goBILDA 5202 / 5203** bare 1:1 motor shaft (e.g. 6000 RPM) | `28.0` | `motorPulleyTeeth / wheelPulleyTeeth` |
| **NeveRest** bare 1:1 motor shaft | `28.0` | `motorPulleyTeeth / wheelPulleyTeeth` |
| **Cypher / Mag Encoder** 1:1 on shaft | `2048.0` | `1.0` (on flywheel) or `encTeeth / wheelTeeth` |
| **Geared output shaft** (e.g. goBILDA 3.7:1 = `103.8`, 5.2:1 = `145.1`, 13.7:1 = `384.5`; NeveRest 3.7:1 = `103.6`) | `bare_CPR × internal_ratio` | `outputPulleyTeeth / wheelPulleyTeeth` (or `1.0` direct) |

### Safety & Fault Handling
- `FsaShooter` enforces `RUN_WITHOUT_ENCODER` + `ZeroPowerBehavior.FLOAT` and polls raw battery voltage every `50 ms` for **feedforward only**.
- `faultAutoRepairEnabled` is **`false` by default**. Wire `shooter.isFaultConfirmed()` (trips after `1.0 s` sustained torque loss such as a thrown belt or dead motor) to gamepad rumble + telemetry first; optionally enable `shooter.enableFaultRepairNow()` or `setFaultAutoRepairEnabled(true)` after bench testing.

---

## 2. 5-Robot Cross-Portability Validation (`DelayAligned_DuBall`)

Simulated across 5 distinct FTC flywheel robots (`N = 30` four-ball bursts @ `220 ms` spacing + `60 s` calm run, **zero `BallTunar` calibration**):

| Robot | Plant (`b0`, Target, Loop) | `Baseline_FSA` Rec / Overshoot | **`DelayAligned_DuBall`** Rec / Overshoot | `DelayAligned` B2 Err | `DelayAligned` Calm PowStd / FP | `Oracle` Rec / Overshoot |
|---|---|---:|---:|---:|---:|---:|
| **`R1 HeavySteel`** | `2200`, `2600 RPM`, `24 ms` | `184.4 ms` / `+4.9 RPM` | **`158.8 ms`** / **`+5.8 RPM`** | `-9.3 RPM` | `0.0415` / `0.08%` | `108.9 ms` / `+6.2 RPM` |
| **`R2 ZAĞANOS`** | `4463`, `1403 RPM`, `24 ms` | `219.0 ms` / `+3.3 RPM` | **`165.0 ms`** / **`+4.4 RPM`** | `-12.2 RPM` | `0.0299` / `0.12%` | `147.9 ms` / `+6.1 RPM` |
| **`R3 LightStealth`** | `7800`, `2200 RPM`, `24 ms` | `222.7 ms` / `+6.8 RPM` | **`219.0 ms`** / **`+22.1 RPM`** | `-34.3 RPM` | `0.0224` / `0.04%` | `197.3 ms` / `+21.4 RPM` |
| **`R4 20 Hz`** | `4000`, `1500 RPM`, `50 ms` | `222.5 ms` / `+3.1 RPM` | **`207.3 ms`** / **`+12.6 RPM`** | `-17.3 RPM` | `0.0354` / `0.35%` | `152.6 ms` / `+10.1 RPM` |
| **`R5 100 Hz`** | `4800`, `1800 RPM`, `10 ms` (`2×` noise) | `220.0 ms` / `+2.9 RPM` | **`192.4 ms`** / **`+4.6 RPM`** | `-18.0 RPM` | `0.0309` / `0.21%` | `129.8 ms` / `+5.4 RPM` |

### Real-Java 6-Robot Verification Suite ([`shooter/tests/`](tests/))
Running `./shooter/tests/run_java_tests.sh` compiles and drives the **actual [`FsaShooter.java`](dropin/FsaShooter.java)** class (Java 8 `-Xlint:all -Werror`, zero Gradle needed) across **R1–R6** and passes **26/26 assertions** (`0` false faults):

| Robot / Suite | Baseline Rec | `FsaShooter` (`DelayAligned`) Rec | Overshoot | Calm PowStd | Det% / FP% |
|---|---:|---:|---:|---:|---:|
| **`R1_HeavySteel`** | `193.0 ms` | **`164.3 ms`** | `+4.2 RPM` | `0.0378` | `25.0%` / `0.00%` |
| **`R2_Zaganos`** | `219.1 ms` | **`159.3 ms`** | `+6.2 RPM` | `0.0314` | `100.0%` / `0.09%` |
| **`R3_LightStealth`** | `222.1 ms` | **`198.2 ms`** | `+38.0 RPM` | `0.0224` | `100.0%` / `0.00%` |
| **`R4_SlowLoop20Hz`** | `221.0 ms` | **`189.5 ms`** | `+19.3 RPM` | `0.0519` | `98.8%` / `0.36%` |
| **`R5_FastLoop100Hz`** | `222.7 ms` | **`188.2 ms`** | `+7.0 RPM` | `0.0316` | `98.8%` / `0.00%` |
| **`R6_HighRpm_EdgeCases`** | — | 8192-CPR 4500 RPM 16-bit wrap (`<=8.4 RPM`), 11.0 V low battery (`0` false faults), OFF→ON spin-up (`0` false shots), 45% torque-loss confirm (`1.33 s`) + auto-clear (`2.02 s`), 20-field JSON round-trip | — | — | **5/5 PASS** |

---

## 3. Reference TeamCode (`shooter/reference/`)

Full ZAĞANOS FTC #25577 TeamCode snapshots (2× goBILDA 6000 RPM Yellow Jacket → GT2 belt → 4″ Rhino flywheel + free-spinning rear roller, `L_plant ≈ 38 ms`, `L_ctrl = 53 ms`, `b0 = 4,462.5 RPM/s`, `τ_coast = 0.79 s`):

- [`Shooter.java`](reference/Shooter.java) — Deployed tournament `FSA_QUAD25` controller.
- [`ShotDetector.java`](reference/ShotDetector.java) — Flywheel RPM-drop shot detector for burst telemetry.
- [`ShooterTunarCore.java`](reference/ShooterTunarCore.java) — Full 6-phase 11–13 candidate ZAĞANOS Tunar engine.
- [`AutoTunarCore.java`](reference/AutoTunarCore.java) — Shared state-machine and logging base for ZAĞANOS Tunars.
- [`ShooterTunar.java`](reference/ShooterTunar.java) — FTC OpMode wrapper for `ShooterTunarCore`.

---

## 4. Real-Robot Tournament Data (`shooter/data/`)

| File | Rows | Contents |
|---|---:|---|
| [`shooter_tuner_11_candidates.csv`](data/shooter_tuner_11_candidates.csv) | 11 | Dec 18 on-robot Tunar arena: `FSA_QUAD25` (`167 ms` rec) vs `FSA_BANG20`, `SIMC_PID`, `TYREUS-LUYBEN`, `STABLE` (`479–803 ms`) |
| [`shooter_fsa_burst_waveform.csv`](data/shooter_fsa_burst_waveform.csv) | 619 | Live 4-ball burst waveforms: legacy PI (`49.3 RPM` spread) vs `FSA_QUAD25` (`23.3 RPM` @ 10.9 V, `6.2 RPM` @ 9.19 V) |
| [`shooter_qual_126_shots.csv`](data/shooter_qual_126_shots.csv) | 126 | 126 tournament qualification shots (`-0.5` to `-10.7 RPM` mean error down to `8.56 V` battery sag) |
| [`shooter_belt_slip_limit_cycle.csv`](data/shooter_belt_slip_limit_cycle.csv) | 351 | Playoff belt-slip forensics (`1.00 ↔ 0.00` @ `5.5 Hz` FSA limit cycle under ~50% torque loss) |

---

## 5. Python Research Simulators (`shooter/sim/`)

Calibrated 1 ms continuous-time flywheel plant matching real match bursts:

| Script | JSON Output | Focus |
|---|---|---|
| [`sim_benchmark.py`](sim/sim_benchmark.py) | [`sim_results.json`](sim/sim_results.json) | Plant calibration + 5 detectors × controller stress-test matrix |
| [`decoupled_benchmark.py`](sim/decoupled_benchmark.py) | [`decoupled_results.json`](sim/decoupled_results.json) | 7 decoupled ball-vs-fault detectors (`IMM3`, `GLRT`, `HMM_Duration`, `MatchedFilter`, `MMAE`, `BOCPD`, `SMC`) |
| [`exp2_zero_overshoot_and_oracle.py`](sim/exp2_zero_overshoot_and_oracle.py) | [`exp2_results.json`](sim/exp2_results.json) | **WriteStamp FSA (`HMM_WriteStamp`)** + **KeepFSA Online `(u_bias, b0_hat)` Fault Repair** vs Physical Oracle |
| [`exp3_beambreak_sensor.py`](sim/exp3_beambreak_sensor.py) | [`exp3_beambreak_results.json`](sim/exp3_beambreak_results.json) | Upstream beam-break / ToF pre-trigger (`0 ms` vs `40–60 ms` lead) |
| [`exp4_cross_robot_portability.py`](sim/exp4_cross_robot_portability.py) | [`exp4_cross_robot_results.json`](sim/exp4_cross_robot_results.json) | 5-robot cross-portability ablation (`DelayAligned_DuBall` + `0.024 * b0`, zero `BallTunar`) |

### Key ZAĞANOS Sim Findings (`S0_Nominal`, `N = 40` 4-ball bursts @ `205 ms` spacing, `1403 RPM`)
- `SIMC_PI`: `306.0 ms` full recovery, `±5.1 RPM` calm jitter, `-67.0 RPM` Ball-2 error (`56.9%` in window)
- `Baseline_FSA` (deployed): `233.1 ms` full recovery, `±14.4 RPM` calm jitter (`0.231` power chatter), `-30.4 RPM` Ball-2 error, `+9.1 RPM` overshoot
- **`HMM_WriteStamp (kQ×0.30)`**: **`197.5 ms`** full recovery, **`±5.0 RPM`** calm jitter (**7× quieter**, `0.033` chatter), **`-3.1 RPM`** Ball-2 error, **`+6.5 RPM`** overshoot (`100%` in window)
- `Oracle (BallKnow)`: `189.3 ms` full recovery, `±5.2 RPM` calm jitter, `+5.6 RPM` overshoot
- **`BeamBreak_40ms (kQ×0.30)`**: **`160.8 ms`** full recovery (`109.6 RPM` max drop vs `166.0 RPM` sensorless), `+7.1 RPM` overshoot
- **Belt-slip (`-40%`) & 1-motor-loss faults:** `MMAE_AdaptiveFSA_KeepFSA` cuts steady-state error from `-63..-83 RPM` (limit cycle) to **`+5.7..+9.0 RPM`** with **0 limit cycles**.

```bash
pip install numpy scipy
python3 shooter/sim/exp4_cross_robot_portability.py
python3 shooter/sim/exp2_zero_overshoot_and_oracle.py
python3 shooter/sim/exp3_beambreak_sensor.py
```
