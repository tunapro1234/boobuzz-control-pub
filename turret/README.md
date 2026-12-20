# CR-Servo Turret — Smith Predictor + DOB, Asymmetric Rational FF & 5-Phase TurretTunar

Live interactive guide: https://boobuzz.tunapro.xyz/docs/turret/

> **Note:** `turret/java/` is **ZAĞANOS TeamCode reference** tailored specifically to **continuous-rotation (CR) servo** turrets (not a drop-in library). See [Adapting to Your Robot](#adapting-to-your-robot) below.

---

## Why Classic PID Fails on a CR-Servo Turret
1. **`74–78 ms` loop + servo dead time** (`L`), causing `±2–5°` limit cycles under standard proportional gains.
2. **Severe stiction cliff & directional asymmetry** (`0 → 128 °/s` jump just past breakaway; `kS+ ≈ 0.046–0.052` vs `kS- ≈ 0.063–0.064`).
3. **`83.6 ms` mechanical coast** (`coastSec`) after power cut, causing overshoot unless anticipated with early `coastCut` braking.

---

## Reference Java Source (`turret/java/`)
- [`Turret.java`](java/Turret.java) — Deployed CR-servo controller combining:
  - **Asymmetric Rational Feedforward** (`p(v) = kS + v / (a - b·v)`, separate `+` and `-` branches)
  - **Smith Predictor** compensating `74–78 ms` transport delay + **Disturbance Observer (DOB)** rejecting unmodeled friction without integral windup
  - **Early `coastCut` braking**, **`±1.88°` HOLD deadband** (`0.75 × 2.5°` shot gate), and chassis angular-rate feedforward (`-ω_robot`) for Shoot-on-the-Move (SOTM)
  - Software limit protection and stall detection
- [`TurretTunarCore.java`](java/TurretTunarCore.java) — **5-phase automated on-robot Turret Tunar**:
  1. Bidirectional open-loop FF sweep (`+` / `-` Rational vs Table LOOCV fit)
  2. Velocity-loop gain sweep (`velKP`) & 10× coast-down measurements (`coastSec`)
  3. Dead-time & Smith-model identification
  4. Closed-loop large-step position sweep (`+90° ↔ -90°`) scoring settle time, overshoot, and creep
  5. Live verification & automatic parameter export
- [`TurretTunar.java`](java/TurretTunar.java) — FTC OpMode wrapper for `TurretTunarCore`.

---

## Adapting to Your Robot
- **If you use a CR-servo turret:** Study `Turret.java` for the asymmetric rational FF curve, Smith predictor buffer, early `coastCut`, and `±1.88°` HOLD deadband (so the servo doesn't chatter inside your shot gate). Re-identify your own `kS+`, `kS-`, `coastSec`, and dead time `L` — never reuse ZAĞANOS constants.
- **If you use a geared DC or brushless motor turret:** Do **not** copy the CR-servo stiction cliff or rational-FF logic. Standard DC velocity/position control + `-ω_robot` chassis rate feedforward + software limits will be simpler and higher-precision on DC hardware.

---

## Verified Performance & Field Forensics (`turret/data/`)

| Metric | Result | Source |
|---|---|---|
| **170°–217° large step settle** | **`0.95–1.23 s`** with **`0.00°–0.05°` overshoot** | [`turret_step_response.csv`](data/turret_step_response.csv) |
| **Cruise / peak slew rate** | **`155–189 °/s`** (peak `207 °/s`) | [`turret_ff_sweep.csv`](data/turret_ff_sweep.csv) |
| **Tournament firing error `\|turret_err\|`** | **`0.97°–1.34°`** qual mean · **`0.45°`** SOTM | [`turret_qual_and_corner_shots.csv`](data/turret_qual_and_corner_shots.csv) |
| **Cable-snag stall forensics** | **`11/11` stalls** strictly in `+` dir (`+11.5°..+22.8°`, `hood=0.10`) with `-2.9°..-4.5°` springback | [`turret_stall_events.csv`](data/turret_stall_events.csv) |
