# FTC #25577 ZAĞANOS — Control Systems, AutoTuners & 3D RK4 Shot Engine

Reference Java controllers, on-robot system-identification AutoTuners, calibrated 1 ms Python research simulators, precomputed 3D shoot-on-the-move (SOTM) ballistic lookup tables, and sanitized December 2026 tournament telemetry from **FTC Team #25577 ZAĞANOS**.

> **Live Interactive Documentation & Benchmarks:**
> - **Shooter Control & Sim Lab:** https://boobuzz.tunapro.xyz/docs/shooter/
> - **CR-Servo Turret (Smith + DOB):** https://boobuzz.tunapro.xyz/docs/turret/
> - **3D RK4 Ballistics & Shot Engine:** https://boobuzz.tunapro.xyz/docs/ballistics/
> - **Interactive Telemetry Dashboard:** https://boobuzz.tunapro.xyz/docs/dash/

---

## Benchmark Highlights (Real Robot & Tournament Data)

| Subsystem | Metric | Standard FTC Baseline | ZAĞANOS Deployed / Research | Source |
|---|---|---:|---:|---|
| **Flywheel Shooter** | Synthetic ball drop recovery (`recMs`) | `479–803 ms` (Lambda PI) | **`167 ms`** (`FSA_QUAD25`, 11-candidate tuner) | [`shooter/data/shooter_tuner_11_candidates.csv`](shooter/data/shooter_tuner_11_candidates.csv) |
| **Flywheel Shooter** | Live 4-ball burst RPM spread | `49.3 RPM` (PI @ 10.65 V) | **`23.3 RPM`** (10.9 V) · **`6.2 RPM`** (9.19 V) | [`shooter/data/shooter_fsa_burst_waveform.csv`](shooter/data/shooter_fsa_burst_waveform.csv) |
| **Flywheel Shooter** | Tournament match mean `ΔRPM` (126 qual shots) | `-402..-442 RPM` w/o voltage comp | **`-0.5` to `-10.7 RPM`** even at `8.56 V` sag | [`shooter/data/shooter_qual_126_shots.csv`](shooter/data/shooter_qual_126_shots.csv) |
| **Flywheel Research Sim** | 4-ball burst recovery / overshoot / calm chatter | `204.6 ms` / `+9.1 RPM` / `0.231` (`Baseline_FSA`) | **`186.0 ms`** / **`+6.5 RPM`** / **`0.033`** (`HMM_WriteStamp`, 7× lower chatter) | [`shooter/sim/exp2_results.json`](shooter/sim/exp2_results.json) |
| **Flywheel Research Sim** | Belt-slip (`-40%`) & 1-motor-loss fault recovery | `-63..-83 RPM` SS error + `5.5 Hz` limit cycle | **`+5.7..+9.0 RPM`** SS error, **0 limit cycles** (`MMAE_AdaptiveFSA_KeepFSA`) | [`shooter/sim/exp2_results.json`](shooter/sim/exp2_results.json) |
| **CR-Servo Turret** | 170°–217° large step settle & overshoot | Classic PID: `±2–5°` limit cycle (`74–78 ms` dead time) | **`0.95–1.23 s`**, **`0.00°–0.05°` overshoot** (`SMITH_DOB`) | [`turret/data/turret_step_response.csv`](turret/data/turret_step_response.csv) |
| **CR-Servo Turret** | Tournament firing error `\|turret_err\|` (139 shots) | `±3–10°` lag during chassis rotation | **`0.97°–1.34°`** qual mean · **`0.45°`** SOTM | [`turret/data/turret_qual_and_corner_shots.csv`](turret/data/turret_qual_and_corner_shots.csv) |
| **3D RK4 Shot Engine** | Precomputed 3D `(d, v_rad, hood)` SOTM table | Vacuum virtual goal (`+6.7..+9.4 in` overshoot @ 80 in/s) | **`32,760` cells** (`513 KB`), `<0.5 in` vertical, **`O(1)`** lookup | [`shot-engine/data/m7_shot_table.bin`](shot-engine/data/m7_shot_table.bin) |
| **3D RK4 Shot Engine** | Full recalibration after hood rebuild | Re-measure every distance manually | **5 physics params** (`FIT_A`): **27 shots / 8.5 min** | [`shot-engine/data/night_before_69_calibration.csv`](shot-engine/data/night_before_69_calibration.csv) |

---

## Repository Layout

```text
boobuzz-control-pub/
├── shooter/
│   ├── README.md          # FSA_QUAD25, 6-phase ShooterTunar, HMM/MMAE & beam-break sims
│   ├── java/              # Shooter.java, ShotDetector.java, ShooterTunarCore.java, AutoTunarCore.java, ShooterTunar.java
│   ├── sim/               # Calibrated 1 ms Python simulator suite + JSON benchmark results
│   └── data/              # 4 sanitized competition & tuner CSVs
├── turret/
│   ├── README.md          # CR-servo SMITH_DOB, Asymmetric Rational FF, 5-phase TurretTunar, stall forensics
│   ├── java/              # Turret.java, TurretTunarCore.java, TurretTunar.java
│   └── data/              # 4 sanitized FF sweep, step response, match shot & stall forensics CSVs
├── shot-engine/
│   ├── README.md          # 5-param FIT_A 3D RK4, Cubic Hermite, 32,760-cell 3D SOTM, BucketShotSolver
│   ├── java/              # ShotTableM7.java, ShotTableM7Builder.java, ShotPhysics.java, BucketShotSolver.java, AimSolver.java, FieldGeom.java, ShotTableGen.java
│   └── data/              # 3 sanitized ballistics CSVs + prebuilt m7_shot_table.bin (513 KB)
└── docs/
    ├── control_benchmark_report.md  # Full Turkish technical benchmark report (Shooter + Turret)
    └── shot_engine_report.md        # Full Turkish technical report (Ballistics + M7 Shot Engine)
```

---

## Honest Field Lessons (Included in the Data)

This repository deliberately preserves **real playoff failure modes** alongside our wins:

1. **Belt-Slip / Single-Motor FSA Hallucination:** During playoffs, a thrown GT2 belt dropped one of the two shooter motors (`~50%` torque). Because our deployed `FSA_QUAD25` predictor assumed the healthy nominal gain `b0`, it predicted acceleration that never arrived and entered a `1.00 ↔ 0.00` (`5.5 Hz`) limit cycle ([`shooter_belt_slip_limit_cycle.csv`](shooter/data/shooter_belt_slip_limit_cycle.csv)). Our post-season research simulator ([`shooter/sim/exp2_zero_overshoot_and_oracle.py`](shooter/sim/exp2_zero_overshoot_and_oracle.py)) reproduces this exact fault and solves it cleanly via decoupled `HMM_WriteStamp` + online `(u_bias, b0_hat)` `MMAE_AdaptiveFSA_KeepFSA`.
2. **Turret Harness Snag Forensics:** Every single match stall (`11/11`) occurred strictly in the `+` rotation direction between `+11.5°` and `+22.8°` when `hood = 0.10`, followed by a `-2.9°` to `-4.5°` elastic springback ([`turret_stall_events.csv`](turret/data/turret_stall_events.csv)).

---

## Quick Start (Python Research Simulators)

The Java files under `*/java/` are clean reference snapshots from our FTC Robot Controller `TeamCode` project. The Python simulator suite under `shooter/sim/` is self-contained and runs out of the box with `numpy` and `scipy`:

```bash
pip install numpy scipy
python3 shooter/sim/exp2_zero_overshoot_and_oracle.py
python3 shooter/sim/exp3_beambreak_sensor.py
```

---

## License

Released under the [MIT License](LICENSE) — Copyright © 2026 FTC Team #25577 ZAĞANOS.
