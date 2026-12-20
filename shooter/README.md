# Flywheel Shooter — Dead-Time FSA Control, 6-Phase AutoTuner & Research Sims

Live interactive guide: https://boobuzz.tunapro.xyz/docs/shooter/

## Hardware & Plant Reality
- **Actuation:** 2× goBILDA 6000 RPM Yellow Jacket motors coupled via GT2 belt to a single 4″ Rhino flywheel with a free-spinning rear roller (`η = 72.5%–76.8%` exit velocity transfer efficiency).
- **Measured Plant (12 V nominal, Dec 18–19 2026):**
  - Dead time: `L_plant ≈ 38 ms` (control loop `dt ≈ 24 ms`, effective FSA predictor horizon `L_ctrl = 53 ms`)
  - Acceleration gain: `b0 = 4,462.5 RPM/s` per unit voltage-normalized command
  - Coast time constant: `τ_coast = 0.79 s`, filter `τ_f = 28 ms`
  - Feedforward: `kS = 0.2628`, `kV = 0.0002812` with battery voltage compensation (`V_nom = 12 V`, clamped `[9 V, 14 V]`)

---

## Deployed Controller (`FSA_QUAD25`) & 6-Phase AutoTuner

### Reference Java Source (`shooter/java/`)
- [`Shooter.java`](java/Shooter.java) — Voltage-compensated **Finite Spectrum Assignment (FSA)** predictor (`distU` dead-time buffer + quadratic boost `kQ` for rapid ball recovery + bounded I-zone integrator).
- [`ShotDetector.java`](java/ShotDetector.java) — Flywheel RPM-drop shot detector for burst telemetry and counting.
- [`ShooterTunarCore.java`](java/ShooterTunarCore.java) — **6-phase automated on-robot tuner**:
  1. Static/velocity feedforward sweep (`kS`, `kV`) + battery normalization
  2. Coast-down & step-response plant ID (`b0`, `τ_coast`, dead time `L`)
  3. High-SNR pulse dead-time confirmation + 1× encoder DFT noise measurement
  4. Automatic synthesis of 11–13 controller candidates (Lambda PI, SIMC PI/PID, Tyreus-Luyben, `FSA_CRISP`, `FSA_BANG20`, `FSA_QUAD25`)
  5. Live on-robot step + synthetic `140 ms` ball-drop validation arena
  6. Pareto ranking (`recMs`, `dropOv`, `stdPow`, `score`) and settings export
- [`AutoTunarCore.java`](java/AutoTunarCore.java) — Shared state-machine and logging harness for on-robot tuners.
- [`ShooterTunar.java`](java/ShooterTunar.java) — FTC OpMode wrapper for `ShooterTunarCore`.

### Real-Robot Benchmark Results (`shooter/data/`)
| File | Rows | Contents |
|---|---:|---|
| [`shooter_tuner_11_candidates.csv`](data/shooter_tuner_11_candidates.csv) | 11 | Dec 18 on-robot arena: `FSA_QUAD25` (`167 ms` rec) vs `FSA_BANG20`, `SIMC_PID`, `TYREUS-LUYBEN`, `STABLE` (`479–803 ms`) |
| [`shooter_fsa_burst_waveform.csv`](data/shooter_fsa_burst_waveform.csv) | 619 | Live 4-ball burst waveforms comparing legacy PI vs `FSA_FAST`, `FSA_BANG20`, `FSA_QUAD25` |
| [`shooter_qual_126_shots.csv`](data/shooter_qual_126_shots.csv) | 126 | 126 tournament qualification shots (`-0.5` to `-10.7 RPM` mean error down to `8.56 V` battery sag) |
| [`shooter_belt_slip_limit_cycle.csv`](data/shooter_belt_slip_limit_cycle.csv) | 351 | Playoff belt-slip forensics (`1.00 ↔ 0.00` @ `5.5 Hz` FSA limit cycle under ~50% torque loss) |

---

## Post-Season Python Research Suite (`shooter/sim/`)

Calibrated 1 ms continuous-time flywheel plant matching real Q14/Q20/Q25 match bursts, benchmarking **decoupled ball-impact vs. mechanism-fault detection** and **zero-overshoot WriteStamp FSA**:

| Script | JSON Output | Focus |
|---|---|---|
| [`sim_benchmark.py`](sim/sim_benchmark.py) | [`sim_results.json`](sim/sim_results.json) | Plant calibration + 5 detectors × controller stress-test matrix |
| [`decoupled_benchmark.py`](sim/decoupled_benchmark.py) | [`decoupled_results.json`](sim/decoupled_results.json) | 7 progressive-certainty decoupled detectors (`IMM3`, `GLRT`, `HMM_Duration`, `MatchedFilter`, `MMAE`, `BOCPD`, `SMC`) |
| [`exp2_zero_overshoot_and_oracle.py`](sim/exp2_zero_overshoot_and_oracle.py) | [`exp2_results.json`](sim/exp2_results.json) | **Write-Time Ball-Torque Stamping (`HMM_WriteStamp`)** + **KeepFSA Online `(u_bias, b0_hat)` Fault Adaptation** vs Physical Oracle |
| [`exp3_beambreak_sensor.py`](sim/exp3_beambreak_sensor.py) | [`exp3_beambreak_results.json`](sim/exp3_beambreak_results.json) | Quantifying upstream beam-break / ToF pre-trigger (`0 ms` vs `40–60 ms` lead) |

### Key Simulator Findings (`S0_Nominal`, `N = 40` 4-ball bursts @ `205 ms` spacing, `1403 RPM`)
- **Healthy Burst (`exp2` / `exp3`):**
  - `Classical_SIMC_PI`: `207.1 ms` med recovery (`56.9%` in `±64.3 RPM` window), `-67.0 RPM` Ball-2 error
  - `Baseline_FSA` (deployed): `204.6 ms` med recovery (`100%` in window), `+9.1 RPM` overshoot, `0.2311` calm power chatter
  - **`HMM_WriteStamp (kQ×0.30)`**: **`186.0 ms`** med recovery (`100%` in window), **`+6.5 RPM`** overshoot, **`-3.1 RPM`** Ball-2 error, **`0.0331`** calm chatter (**7× quieter**)
  - **`BeamBreak_40ms (kQ×0.30)`**: **`146.8 ms`** med recovery (`109.6 RPM` max drop vs `166.0 RPM` sensorless), **`+7.1 RPM`** overshoot
- **Mechanism Faults (`F1_BeltSlip40` & `F4_OneMotor50`):**
  - `Baseline_FSA`: `-63.0` / `-82.9 RPM` steady-state error, **sustained limit cycle**, `0%–15%` burst shots in window
  - **`MMAE_AdaptiveFSA_KeepFSA`**: **`+5.7`** / **`+9.0 RPM`** steady-state error, **zero limit cycle**, detects fault in `278–317 ms`, tracks within ~10% of the theoretical `Oracle_PhysicalLimit`

### Running the Simulations
```bash
pip install numpy scipy
python3 shooter/sim/sim_benchmark.py
python3 shooter/sim/decoupled_benchmark.py
python3 shooter/sim/exp2_zero_overshoot_and_oracle.py
python3 shooter/sim/exp3_beambreak_sensor.py
```
*(All scripts run standalone using the pre-calibrated empirical pulse bank in `sim_results.json`.)*
