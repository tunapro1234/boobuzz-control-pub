# CR-Servo Turret — Smith Predictor + DOB, Asymmetric Rational FF & 5-Phase AutoTuner

Live interactive guide: https://boobuzz.tunapro.xyz/docs/turret/

## Why Classic PID Fails on a CR-Servo Turret
Continuous-rotation (CR) servos driving a geared turret exhibit three nonlinearities that break standard FTC PID loops:
1. **74–78 ms loop + servo dead time** (`L`), causing `±2–5°` limit cycles under aggressive proportional gains.
2. **Severe nonlinear deadband & cliff** (`0 → 128 °/s` jump just past breakaway) with **`+` vs `-` directional asymmetry** (`kS+ ≈ 0.046–0.052` vs `kS- ≈ 0.063–0.064`).
3. **83.6 ms mechanical coast** after cutting servo power (`coastSec`), which causes overshoot unless anticipated during braking.

---

## Architecture (`SMITH_DOB` + Asymmetric Rational FF)

### Reference Java Source (`turret/java/`)
- [`Turret.java`](java/Turret.java) — Deployed turret controller combining:
  - **Asymmetric Rational Feedforward** (`p(v) = kS + v / (a - b·v)`, separate `+` and `-` branches) fitted via LOOCV
  - **Smith Predictor** compensating the measured `74–78 ms` transport delay
  - **Disturbance Observer (DOB)** rejecting unmodeled friction and chassis coupling without integral windup
  - **Early `coastCut` braking** and chassis angular-velocity feedforward (`-ω_robot`) for Shoot-on-the-Move (SOTM)
  - Software limit protection and stall detection
- [`TurretTunarCore.java`](java/TurretTunarCore.java) — **5-phase automated on-robot turret tuner**:
  1. Bidirectional open-loop FF sweep (`+` / `-` Rational vs Table LOOCV fit)
  2. Velocity-loop gain sweep (`velKP`) & 10× pure coast-down measurements (`coastSec`)
  3. Dead-time & Smith-model identification
  4. Closed-loop large-step position sweep (`+90° ↔ -90°`) evaluating settle time, overshoot, and creep
  5. Live verification & automatic parameter export
- [`TurretTunar.java`](java/TurretTunar.java) — FTC OpMode wrapper for `TurretTunarCore`.

---

## Verified Performance & Field Forensics (`turret/data/`)

| Metric | Result | Source |
|---|---|---|
| **170°–217° large step settle** | **`0.95–1.23 s`** with **`0.00°–0.05°` overshoot** | [`turret_step_response.csv`](data/turret_step_response.csv) |
| **Cruise / peak slew rate** | **`155–189 °/s`** (peak `207 °/s`) | [`turret_ff_sweep.csv`](data/turret_ff_sweep.csv) |
| **Tournament firing error `\|turret_err\|`** | **`0.97°–1.34°`** qual mean (`±7.0°..±16.0°` HIVE budget) · **`0.45°`** SOTM | [`turret_qual_and_corner_shots.csv`](data/turret_qual_and_corner_shots.csv) |
| **Far-corner geometry (`47.6″`, oblique approach)** | Real lateral margin computed from `FieldGeom` + `approach_deg` vs `±2.5°` firing gate | [`turret_qual_and_corner_shots.csv`](data/turret_qual_and_corner_shots.csv) |
| **Cable-snag stall forensics** | **`11/11` stalls** occurred strictly in `+` dir (`+11.5°..+22.8°`, `hood=0.10`) with `-2.9°..-4.5°` elastic springback | [`turret_stall_events.csv`](data/turret_stall_events.csv) |

### Data Files (`turret/data/`)
- [`turret_ff_sweep.csv`](data/turret_ff_sweep.csv) (75 rows) — Bidirectional power-to-velocity sweep (`+` vs `-` asymmetry & deadband cliff).
- [`turret_step_response.csv`](data/turret_step_response.csv) (125 rows) — 180° zero-overshoot step response with `brake_cut` timing.
- [`turret_qual_and_corner_shots.csv`](data/turret_qual_and_corner_shots.csv) (139 rows) — Qualification + far-corner shot errors vs geometric HIVE angle budget.
- [`turret_stall_events.csv`](data/turret_stall_events.csv) (11 rows) — Complete tournament stall log proving the hood-low cable snag root cause.
