# 3D RK4 Physics Shot Engine (`ShotTableM7`) & `BucketShotSolver`

Live interactive guide: https://boobuzz.tunapro.xyz/docs/ballistics/

## Why a 5-Parameter Physics Model Beats Hand-Tuned Lookup Tables
Traditional FTC shooting tables interpolate manually tested `(distance → RPM, hood)` points. Whenever a hood linkage shifts or a target height changes, the entire table becomes invalid — and 1D static tables paired with vacuum "virtual goal" SOTM overshoot by **`+6.7` to `+9.4 in`** when retreating at `80 in/s` because quadratic air drag breaks Galilean invariance.

ZAĞANOS replaces manual point tables with a **5-parameter physical model (`FIT_A`)** integrated with **3D 4th-order Runge-Kutta (RK4)** and quadratic aerodynamic drag (`c_d = 0.020 m⁻¹`, near-zero Magnus spin `C_L ≈ 0` thanks to a free-spinning rear roller giving `η = 72.5%–76.8%` exit efficiency):
- **Fast recalibration:** Full night-before calibration took **62 minutes / 69 test shots** across range and hood sweeps; after a physical hood rebuild (`0.01..0.45 → 0.10..0.78`), re-fitting all `20–110 in` required only **27 shots in 8.5 minutes**.
- **Precomputed 3D SOTM Lookup (`m7_shot_table.bin`):** `91 × 20 × 18 = 32,760` cells across `(distance, radial_velocity, hood)`, packed into **`513 KB`** with **`O(1)`** runtime trilinear + Cubic Hermite lookup and **`<0.5 in`** vertical / **`<0.2 in`** lateral accuracy.
- **Zero-measurement target transfer (`BucketShotSolver`):** Reuses the exact same 5 calibrated physics parameters to generate a `51 × 8 × 7` (`2,856`-cell) 3D SOTM table for a `10.24″ × 10.24″` floor bucket in **`<50 ms`** on-robot with zero new test shots.
- **Live margin shifting:** Every cell stores `[rpmMin, rpmMax, tof, entryDeg]` so drivers can shift `physAimBias ∈ [-0.85, +0.85]` and `m7HoodBias ∈ [-1, +1]` inside the safe scoring window without re-simulating.

---

## Reference Java Source (`shot-engine/java/`)
- [`ShotPhysics.java`](java/ShotPhysics.java) — 3D RK4 projectile integrator with quadratic drag, free-roller `k_v(hood)` efficiency curve, and rim-clearance evaluation.
- [`ShotTableM7.java`](java/ShotTableM7.java) — On-robot `O(1)` 3D `(d, v_rad, hood)` lookup engine loading `m7_shot_table.bin`, with drag-compensated lateral/radial SOTM iteration and live bias shifting.
- [`ShotTableM7Builder.java`](java/ShotTableM7Builder.java) — Runtime / offline builder producing the binary 3D table from `ShotPhysics`.
- [`ShotTableGen.java`](java/ShotTableGen.java) — Offline Java generator & validation harness for `m7_shot_table.bin` (verifies `<0.5 in` vertical / `<0.2 in` lateral SOTM accuracy).
- [`BucketShotSolver.java`](java/BucketShotSolver.java) — Generalized `<50 ms` on-robot 3D RK4 solver for arbitrary target height/diameter (e.g., floor bucket).
- [`AimSolver.java`](java/AimSolver.java) — Turret-offset kinematics (`xt, yt`), alliance target selection, and match-scoped `aimTrimDeg`.
- [`FieldGeom.java`](java/FieldGeom.java) — Exact FTC field & HIVE goal opening geometry (computes oblique approach angle budgets).

---

## Prebuilt Binary Table & Sanitized Calibration Data (`shot-engine/data/`)

| File | Size / Rows | Contents |
|---|---:|---|
| [`m7_shot_table.bin`](data/m7_shot_table.bin) | `513 KB` (`32,760` cells) | Exact deployed 3D `(d, v_rad, hood)` RK4 SOTM lookup table |
| [`m7_fit_a_static_table.csv`](data/m7_fit_a_static_table.csv) | 86 rows | `FIT_A` static slice (`25–110 in`): `hoodOpt`, `thetaDeg`, `kv`, `etaPct`, `[rpmMin, rpmMid, rpmMax]`, `tolRpm`, `tofSec`, `entryDeg` |
| [`night_before_69_calibration.csv`](data/night_before_69_calibration.csv) | 127 rows | Complete 62-minute night-before calibration session (`elapsed_min`, `dist_in`, `hood`, `target_rpm`, `actual_rpm`) |
| [`burst_4de4_47in.csv`](data/burst_4de4_47in.csv) | 111 rows | Long-range `47.60″` 4/4 burst in `1.20 s` (`-0.21°..-0.29°` turret error) |
