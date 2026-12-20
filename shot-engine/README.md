# 3D RK4 Physics Shot Engine (`ShotTableM7`) & `BucketShotSolver`

Live interactive guide: https://boobuzz.tunapro.xyz/docs/ballistics/

---

## Why a 5-Parameter Physics Model Beats Hand-Tuned Tables
1D static lookup tables break whenever a hood linkage shifts, and vacuum "virtual goal" SOTM overshoots by **`+6.7` to `+9.4 in`** when retreating at `80 in/s` because quadratic air drag breaks Galilean invariance.

ZAĞANOS integrates a **5-parameter physical model (`FIT_A`)** with **3D RK4** and quadratic drag (`c_d = 0.020 m⁻¹`, near-zero Magnus spin thanks to a free-spinning rear roller giving `η = 72.5%–76.8%` exit efficiency):
- **Fast recalibration:** Full night-before calibration took **62 min / 69 shots**; after a physical hood rebuild, re-fitting `20–110 in` took **27 shots / 8.5 min**.
- **Precomputed 3D SOTM table (`m7_shot_table.bin`):** `91 × 20 × 18 = 32,760` cells across `(distance, radial_velocity, hood)`, packed into **`513 KB`** with **`O(1)`** trilinear + Cubic Hermite lookup (`<0.5 in` vertical / `<0.2 in` lateral accuracy).
- **Zero-shot target transfer (`BucketShotSolver`):** Reuses the same 5 parameters to build a `2,856`-cell 3D SOTM floor-bucket table in **`<50 ms`** on-robot with zero new test shots.
- **Live margin shifting:** Every cell stores `[rpmMin, rpmMax, tof, entryDeg]` so drivers can bias `physAimBias ∈ [-0.85, +0.85]` and `m7HoodBias ∈ [-1, +1]` inside the scoring window without re-simulating.

---

## Standalone Pure Java vs. Reference TeamCode (`shot-engine/java/`)

### Standalone Pure Java (Zero FTC SDK / TeamCode Dependencies)
- [`ShotTableM7.java`](java/ShotTableM7.java) — On-robot `O(1)` 3D `(d, v_rad, hood)` lookup engine loading `m7_shot_table.bin`, with drag-compensated lateral/radial SOTM iteration and live bias shifting.
- [`ShotTableGen.java`](java/ShotTableGen.java) — Offline pure-Java generator & accuracy verifier for `m7_shot_table.bin`.

### Reference TeamCode
- [`ShotPhysics.java`](java/ShotPhysics.java) — 3D RK4 projectile integrator with quadratic drag, free-roller `k_v(hood)` curve, and rim-clearance checks.
- [`ShotTableM7Builder.java`](java/ShotTableM7Builder.java) — Runtime / offline 3D table builder from `ShotPhysics`.
- [`BucketShotSolver.java`](java/BucketShotSolver.java) — `<50 ms` on-robot 3D RK4 solver for arbitrary target height/diameter.
- [`AimSolver.java`](java/AimSolver.java) — Turret-offset kinematics (`xt, yt`), alliance target selection, and `aimTrimDeg`.
- [`FieldGeom.java`](java/FieldGeom.java) — FTC field & HIVE goal geometry (oblique approach angle budgets).

---

## Adapting to a New Game or Robot
1. Edit target height, opening width/tilt (`FieldGeom` / `ShotTableGen` constants), and your projectile's mass & drag `c_d`.
2. Run a **6-distance empirical calibration** (~30–60 min) recording `(distance, hood, RPM, hit/miss)` to fit your launcher's exit efficiency curve `k_v(hood)` and release angle offset.
3. Run `ShotTableGen.java` on your laptop to regenerate `m7_shot_table.bin` and drop `ShotTableM7.java` + the new `.bin` into your robot project.

---

## Binary Table & Calibration Data (`shot-engine/data/`)

| File | Size / Rows | Contents |
|---|---:|---|
| [`m7_shot_table.bin`](data/m7_shot_table.bin) | `513 KB` (`32,760` cells) | Deployed 3D `(d, v_rad, hood)` RK4 SOTM lookup table |
| [`m7_fit_a_static_table.csv`](data/m7_fit_a_static_table.csv) | 86 rows | `FIT_A` static slice (`25–110 in`): `hoodOpt`, `thetaDeg`, `kv`, `etaPct`, `[rpmMin, rpmMid, rpmMax]`, `tofSec`, `entryDeg` |
| [`night_before_69_calibration.csv`](data/night_before_69_calibration.csv) | 127 rows | Complete 62-minute night-before calibration log |
| [`burst_4de4_47in.csv`](data/burst_4de4_47in.csv) | 111 rows | Long-range `47.60″` 4/4 burst in `1.20 s` (`-0.21°..-0.29°` turret error) |
