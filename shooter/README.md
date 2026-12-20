# Flywheel Shooter — Drop-In `FsaShooter`, Tunars & Python Sim Lab

Live interactive guide: https://boobuzz.tunapro.xyz/docs/shooter/

---

## 1. Standalone Drop-In Kit (`shooter/dropin/`)

Zero third-party dependencies. Verified **0 warnings against FTC SDK 12.0.0**.

| File | Purpose |
|---|---|
| [`FsaShooter.java`](dropin/FsaShooter.java) | Self-contained flywheel controller: time-indexed FSA dead-time predictor (`20–120 Hz` `dt`-invariant), `50 ms` raw FF-only voltage comp, 16-bit REV velocity wrap expansion, 10-state `HMM_Duration` ball detector + WriteStamp FSA, and `1.0 s` fault detector (`isFaultConfirmed()`) with optional KeepFSA repair (OFF by default) |
| [`ShooterTunarOpMode.java`](dropin/ShooterTunarOpMode.java) | 5-stage on-robot **Shooter Tunar** (~60 s, no balls/feeder needed): `MOTOR` → `FF` (auto-breakaway) → `PLANT` (`L`, `b0`, `τ`) → `NOISE` → `VALIDATE` shootout → saves `/sdcard/FIRST/tunar/shooter_tunar.json` + prints 1-line `setGains(...)` |
| [`BallTunarOpMode.java`](dropin/BallTunarOpMode.java) | Optional **Ball Tunar**: fire 3–5 shots (feeder motor/CRServo or hand-feed) to measure your exact `expectedBallDropRpm` and `ballDurationSec`, updating the JSON in place while preserving all `ShooterTunar` gains |

### Adapting to Your Robot
- **1 or 2 motors:** Set `MOTOR_2_NAME = ""` in the Tunars and use the 1-motor constructor `new FsaShooter(m1, ticksPerRev, voltageSensor)`.
- **Different encoders / gearing:** Set `TICKS_PER_REV` (`28` Yellow Jacket, `2048` Cypher, `8192` REV Through Bore) and call `.setGearRatio(wheelPerEncoder)` if the encoder is not 1:1 with the wheel.
- **No balls yet?** Skip `BallTunarOpMode` — `FsaShooter` defaults to `expectedBallDropRpm = 0.0` (auto-scales to `0.08 * targetRpm`) combined with your measured `noiseStdRpm`.
- **Safety:** Leave `faultAutoRepairEnabled = false` initially; wire `shooter.isFaultConfirmed()` to gamepad rumble + telemetry first.

---

## 2. Reference TeamCode (`shooter/reference/`)

Full ZAĞANOS FTC #25577 TeamCode snapshots (2× goBILDA 6000 RPM Yellow Jacket → GT2 belt → 4″ Rhino flywheel + free-spinning rear roller, `L_plant ≈ 38 ms`, `L_ctrl = 53 ms`, `b0 = 4,462.5 RPM/s`, `τ_coast = 0.79 s`):

- [`Shooter.java`](reference/Shooter.java) — Deployed tournament `FSA_QUAD25` controller.
- [`ShotDetector.java`](reference/ShotDetector.java) — Flywheel RPM-drop shot detector for burst telemetry.
- [`ShooterTunarCore.java`](reference/ShooterTunarCore.java) — Full 6-phase 11–13 candidate ZAĞANOS Tunar engine.
- [`AutoTunarCore.java`](reference/AutoTunarCore.java) — Shared state-machine and logging base for ZAĞANOS Tunars.
- [`ShooterTunar.java`](reference/ShooterTunar.java) — FTC OpMode wrapper for `ShooterTunarCore`.

---

## 3. Real-Robot Tournament Data (`shooter/data/`)

| File | Rows | Contents |
|---|---:|---|
| [`shooter_tuner_11_candidates.csv`](data/shooter_tuner_11_candidates.csv) | 11 | Dec 18 on-robot Tunar arena: `FSA_QUAD25` (`167 ms` rec) vs `FSA_BANG20`, `SIMC_PID`, `TYREUS-LUYBEN`, `STABLE` (`479–803 ms`) |
| [`shooter_fsa_burst_waveform.csv`](data/shooter_fsa_burst_waveform.csv) | 619 | Live 4-ball burst waveforms: legacy PI (`49.3 RPM` spread) vs `FSA_QUAD25` (`23.3 RPM` @ 10.9 V, `6.2 RPM` @ 9.19 V) |
| [`shooter_qual_126_shots.csv`](data/shooter_qual_126_shots.csv) | 126 | 126 tournament qualification shots (`-0.5` to `-10.7 RPM` mean error down to `8.56 V` battery sag) |
| [`shooter_belt_slip_limit_cycle.csv`](data/shooter_belt_slip_limit_cycle.csv) | 351 | Playoff belt-slip forensics (`1.00 ↔ 0.00` @ `5.5 Hz` FSA limit cycle under ~50% torque loss) |

---

## 4. Python Research Simulators (`shooter/sim/`)

Calibrated 1 ms continuous-time flywheel plant matching real match bursts:

| Script | JSON Output | Focus |
|---|---|---|
| [`sim_benchmark.py`](sim/sim_benchmark.py) | [`sim_results.json`](sim/sim_results.json) | Plant calibration + 5 detectors × controller stress-test matrix |
| [`decoupled_benchmark.py`](sim/decoupled_benchmark.py) | [`decoupled_results.json`](sim/decoupled_results.json) | 7 decoupled ball-vs-fault detectors (`IMM3`, `GLRT`, `HMM_Duration`, `MatchedFilter`, `MMAE`, `BOCPD`, `SMC`) |
| [`exp2_zero_overshoot_and_oracle.py`](sim/exp2_zero_overshoot_and_oracle.py) | [`exp2_results.json`](sim/exp2_results.json) | **WriteStamp FSA (`HMM_WriteStamp`)** + **KeepFSA Online `(u_bias, b0_hat)` Fault Repair** vs Physical Oracle |
| [`exp3_beambreak_sensor.py`](sim/exp3_beambreak_sensor.py) | [`exp3_beambreak_results.json`](sim/exp3_beambreak_results.json) | Upstream beam-break / ToF pre-trigger (`0 ms` vs `40–60 ms` lead) |

### Key Simulator Findings (`S0_Nominal`, `N = 40` 4-ball bursts @ `205 ms` spacing, `1403 RPM`)
- `SIMC_PI`: `306.0 ms` full recovery, `±5.1 RPM` calm jitter, `-67.0 RPM` Ball-2 error (`56.9%` in window)
- `Baseline_FSA` (deployed): `233.1 ms` full recovery, `±14.4 RPM` calm jitter (`0.231` power chatter), `-30.4 RPM` Ball-2 error, `+9.1 RPM` overshoot
- **`HMM_WriteStamp (kQ×0.30)`** (ported into `FsaShooter.java`): **`197.5 ms`** full recovery, **`±5.0 RPM`** calm jitter (**7× quieter**, `0.033` chatter), **`-3.1 RPM`** Ball-2 error, **`+6.5 RPM`** overshoot (`100%` in window)
- `Oracle (BallKnow)`: `189.3 ms` full recovery, `±5.2 RPM` calm jitter, `+5.6 RPM` overshoot
- **`BeamBreak_40ms (kQ×0.30)`**: **`160.8 ms`** full recovery (`109.6 RPM` max drop vs `166.0 RPM` sensorless), `+7.1 RPM` overshoot
- **Belt-slip (`-40%`) & 1-motor-loss faults:** `MMAE_AdaptiveFSA_KeepFSA` cuts steady-state error from `-63..-83 RPM` (limit cycle) to **`+5.7..+9.0 RPM`** with **0 limit cycles**.

```bash
pip install numpy scipy
python3 shooter/sim/exp2_zero_overshoot_and_oracle.py
python3 shooter/sim/exp3_beambreak_sensor.py
```
