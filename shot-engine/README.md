# 3D RK4 Physics Shot Engine (`ShotTableM7`, `ShotTableGen` & `BucketShotSolver`)

Live interactive guide: https://boobuzz.tunapro.xyz/docs/ballistics/

> **DO NOT DEPLOY ZAĞANOS'S `m7_shot_table.bin` ON ANOTHER ROBOT!**
> [`shot-engine/data/m7_shot_table.bin`](data/m7_shot_table.bin) is precomputed specifically for Team #25577's 4″ Rhino + free-roller launcher, hood range (`0.10..0.78`), launch height (`10.0 in`), and 2026 HIVE goal (`53.5″` bottom, `14″` apex, `30°` tilt). **Always generate your own `.bin` with `ShotTableGen` for your robot and game target.**

---

## 1. Standalone Pure-Java 8 Runtime (`ShotTableM7`), Generator (`ShotTableGen`) & Bucket Solver (`BucketShotSolver`)

All 3 files in [`shot-engine/java/`](java/) ([`ShotTableM7.java`](java/ShotTableM7.java), [`ShotTableGen.java`](java/ShotTableGen.java), [`BucketShotSolver.java`](java/BucketShotSolver.java)) are **100% pure Java 8** with zero FTC SDK or TeamCode dependencies (package `org.firstinspires.ftc.teamcode.aim`).

### Loading Your Generated Table on the Robot (`ShotTableM7`)
Choose whichever storage location fits your `TeamCode` workflow — each loader returns a `ShotTableM7` instance:

| Method | Where to Put Your `.bin` File | Use Case |
|---|---|---|
| `ShotTableM7.loadFromResource()` / `loadFromResource("/m7_shot_table.bin")` | `TeamCode/src/main/resources/m7_shot_table.bin` | Bundled on classpath inside the APK (zero extra setup) |
| `ShotTableM7.load(InputStream)` | `TeamCode/src/main/assets/m7_shot_table.bin` (via `hardwareMap.appContext.getAssets().open("m7_shot_table.bin")`) | Android assets or any custom stream |
| `ShotTableM7.loadFromFile(File)` / `loadFromFile(String)` | `/sdcard/FIRST/m7_shot_table.bin` (or `/sdcard/FIRST/tunar/...`) | Hot-swap a newly generated table over `adb` without rebuilding the APK |

```java
import org.firstinspires.ftc.teamcode.aim.ShotTableM7;

// Once during init():
ShotTableM7 table = ShotTableM7.loadFromResource("/m7_shot_table.bin");
// Or from Android assets:
// ShotTableM7 table = ShotTableM7.load(hardwareMap.appContext.getAssets().open("m7_shot_table.bin"));
// Or directly from Control Hub storage:
// ShotTableM7 table = ShotTableM7.loadFromFile(new File("/sdcard/FIRST/m7_shot_table.bin"));

// Zero-allocation hot-path lookup inside loop():
ShotTableM7.Result shot = new ShotTableM7.Result(); // allocate once as a field
boolean ok = table.solveMoving(distIn, vRadInS, vTanInS, aimBias, hoodBias, shot);
if (ok) {
    shooter.setTargetRpm(shot.rpm);
    hood.setPosition(shot.hood);
    turret.setTargetDeg(goalYawDeg + shot.leadYawDeg);
}
```

### Compiling & Running `ShotTableGen` on Your Laptop

`ShotTableGen.java` declares `package org.firstinspires.ftc.teamcode.aim;`, so compile with `--release 8 -d` to emit the matching package directory:

```bash
# From the repository root:
javac --release 8 -d /tmp/shot_gen shot-engine/java/*.java

# Print all flags and defaults:
java -cp /tmp/shot_gen org.firstinspires.ftc.teamcode.aim.ShotTableGen --help

# Generate a custom table for your robot & target (empirical calibration):
java -cp /tmp/shot_gen org.firstinspires.ftc.teamcode.aim.ShotTableGen \
  --out TeamCode/src/main/resources/m7_shot_table.bin \
  --target-z 60.0 --target-radius 7.0 --target-tilt-deg 30.0 \
  --launch-z 12.0 --margin 2.0 --cd 0.020 \
  --kvMax 0.160 --dkv 0.0 --hTau 10.0 \
  --theta0 80.0 --thetaSlope -30.0 \
  --hood-min 0.10 --hood-max 0.78 --hood-steps 18 \
  --rpm-min 800 --rpm-max 3500 --preferred-max-rpm 2200

# Fixed-hood direct-drive shooter (first-principles wheel/ball physics, degree-indexed hood):
java -cp /tmp/shot_gen org.firstinspires.ftc.teamcode.aim.ShotTableGen \
  --out TeamCode/src/main/resources/m7_shot_table.bin \
  --hood-steps 1 --hood-min 62 \
  --rpm-min 2500 --rpm-max 4500 --preferred-max-rpm 4200 \
  --wheel-radius-in 1.0 --slip-factor 0.65 \
  --ball-mass-kg 0.15 --ball-radius-m 0.06 --drag-cd 0.47 \
  --target-z 72 --target-radius 9 --target-tilt-deg 0 --launch-z 14

# Run ZAĞANOS's 3D RK4 regression verification suite:
java -cp /tmp/shot_gen org.firstinspires.ftc.teamcode.aim.ShotTableGen --verify-zaganos --out /tmp/zaganos.bin

# Or run the full zero-dependency shot-engine test script (compiles, byte-verifies ZAĞANOS, tests fixed-hood & BucketShotSolver):
./shot-engine/tests/run_shot_engine_tests.sh
```

### `ShotTableGen` CLI Flags Reference

| Flag | Purpose |
|---|---|
| `--help`, `-h` | Show full usage, units, and defaults |
| `--out <path>` | Output path for the generated `.bin` lookup table |
| `--preset <name>` | Base calibration preset (`zaganos-fita` default, or `zaganos-oldm7`) |
| `--target-z <in>` | Target opening center height above the floor (inches) |
| `--target-radius <in>` | Target opening half-span / radius (inches) |
| `--target-tilt-deg <deg>` | Opening plane tilt from vertical (`0°` = vertical mouth, `30°` = tilted HIVE mouth, `90°` = horizontal hoop/bucket) |
| `--hood-min`, `--hood-max`, `--hood-steps` | Hood grid range and step count (use `--hood-steps 1` for a **fixed-hood** shooter; values `> 1.5` auto-index in degrees) |
| `--rpm-min`, `--rpm-max`, `--preferred-max-rpm` | Flywheel RPM search bounds and soft RPM ceiling for `hoodOpt(d)` selection |
| `--wheel-radius-in`, `--slip-factor` | First-principles flywheel speed gain (`kvMax = slip * 2πR / 60`) when `--kvMax` is not specified |
| `--ball-mass-kg`, `--ball-radius-m`, `--drag-cd`, `--air-density` | First-principles quadratic drag `c_d = 0.5·ρ·C_D·A/m` when `--cd` is not specified |
| `--kvMax`, `--dkv`, `--hTau` | Direct empirical exit-speed efficiency curve `k_v(h) = kvMax - dkv · exp(-h / hTau)` (`in/s per RPM`) |
| `--theta0`, `--thetaSlope` | Launch elevation angle `θ(h) = theta0 + thetaSlope · h` (`deg`) — **must use `thetaSlope < 0`** for normalized adjustable hoods |
| `--cd`, `--launch-z` (`--z0`), `--margin` | Direct quadratic drag `c_d` (`m⁻¹`), launch height `z_0` (`in`), and ball+safety margin (`in`) |
| `--dist-min`, `--dist-max`, `--dist-steps` | Horizontal distance grid bounds and step count (`>= 2`) |
| `--vr-min`, `--vr-max`, `--vr-steps`, `--vt-max` | Radial & lateral robot-velocity SOTM grid bounds (`in/s`) |
| `--verify-zaganos` | Run ZAĞANOS's 33-case 3D RK4 SOTM suite (`Check 0` Hermite `< 0.0025 RPM`, `Check 1` 200 interior cells `< 0.5 in`, `Check 2` 3D SOTM `< 0.5 in` vertical / `< 0.2 in` lateral) |

---

## 2. Physics Equations, Units & Orientation Conventions

Why a 5-parameter RK4 model beats hand-tuned lookup tables: 1D static tables break whenever a hood linkage shifts, and vacuum "virtual goal" SOTM overshoots by **`+6.7` to `+9.4 in`** when retreating at `80 in/s` because quadratic air drag breaks Galilean invariance.

### Launch Kinematics & `thetaSlopeDeg < 0` Convention
- **Exit speed:** `v_0(h, RPM) = k_v(h) · RPM · 0.0254` `[m/s]`, where `k_v(h) = kvMax - dkv · exp(-h / hTau)` `[in/s/RPM]`.
  - Example: a 4″ wheel has surface speed `2π·2 / 60 = 0.20944 in/s/RPM`; ZAĞANOS's free-spinning rear roller achieves `η = k_v / 0.20944 = 74.8%–76.8%` with near-zero Magnus spin.
- **Launch elevation:** `θ(h) = theta0Deg + thetaSlopeDeg · h` `[deg]`.
- **`thetaSlopeDeg < 0` convention (mandatory for adjustable hoods):** `hoodOpt(d)` enforces a monotonic **non-decreasing** hood curve with distance `d` (via PAVA isotonic regression). Therefore `h = hMin` must be your **steepest** angle (close shots) and `h = hMax` your **flattest** angle (far shots), giving **`thetaSlopeDeg < 0`** (e.g. `79.88° - 30.03° · h`). If your servo physically moves the opposite direction, invert it in your hood wrapper (`servo.setPosition(1.0 - hood)`).

### 3D RK4 + Quadratic Drag (`SI` inside integrator)
With gravity `g = 9.81 m/s²` and quadratic drag `c_d = 0.5 · ρ · C_D · A / m` `[m⁻¹]` (`0.020 m⁻¹` for a `2.8″`, `57 g` smooth ball):
```
a_x = -c_d · |v| · v_x
a_y = -c_d · |v| · v_y
a_z = -g - c_d · |v| · v_z
```
Initial velocity with turret lead angle `ψ`, radial robot velocity `v_rad` (`+` = toward target), and tangential velocity `v_tan`:
```
hSpeed = v_0 · cos(θ)
v_x(0) = hSpeed · cos(ψ) + v_rad
v_y(0) = hSpeed · sin(ψ) + v_tan
v_z(0) = v_0 · sin(θ)
```
Target-plane intersection uses **Cubic Hermite** root-finding (`dt = 20 ms` matches `0.1 ms` truth to `< 0.0025 RPM`), and runtime lookup uses `v_0`-space trilinear interpolation (`O(1)`, zero heap allocation).

### Drag-Cancelling 3D Shoot-on-the-Move (SOTM)
`ShotTableM7.solveMoving(...)` runs up to 4 fixed-point iterations (`< 2 RPM` convergence):
1. Pick turret lead `ψ = arcsin(-v_tan / hSpeed)` so `v_y(0) = hSpeed · sin(ψ) + v_tan ≡ 0` — lateral drag drift cancels identically (`< 0.2 in`).
2. Feed the reduced radial launch velocity `v_rad_eff = v_rad + sqrt(hSpeed² - v_tan²) - hSpeed` into the 3D `(d, v_rad, hood)` table (`< 0.5 in` vertical error).
3. If the nominal hood falls out of envelope, it searches outward in `0.005` hood steps automatically.

---

## 3. `FIT_A` Empirical Calibration Workflow (~30–60 min)

ZAĞANOS calibrated the entire `20–110 in` 3D SOTM table (`32,760` cells, `513 KB`) in **62 minutes / 69 settings** the night before competition, and re-fit after a physical hood rebuild in **8.5 minutes / 27 shots**:

1. **Measure hardware constants first:** Measure launch height `z_0`, target geometry (`--target-z`, `--target-radius`, `--target-tilt-deg`), and projectile `c_d = 0.5 · ρ · C_D · A / m` (`ρ = 1.225 kg/m³`, `C_D ≈ 0.47` for a smooth sphere).
2. **Bracket 5–6 distances:** Place the robot stationary at 5–6 distances from close to max range (e.g. `25"`, `35"`, `50"`, `70"`, `80"`). At mid-range, test 2–4 different hood angles to decouple `k_v(h)` from `θ(h)`.
3. **Find the low-rim and high-rim RPM edges:** At each `(d, hood)`, step RPM until shots clip the bottom edge (`LOW`) and top edge (`HIGH`), recording `(d, hood, RPM, LOW/IN/HIGH)`.
4. **Fit `(kvMax, dkv, hTau, theta0Deg, thetaSlopeDeg)`:** Fit the 5 parameters so simulated crossings sit centered inside your `IN` brackets and outside `LOW`/`HIGH` misses (for a fixed hood, set `dkv = 0` and `thetaSlopeDeg = 0` so you only fit `kvMax` and `theta0Deg`).
5. **Generate & verify:** Run `ShotTableGen`, deploy `m7_shot_table.bin`, verify stationary shots across your range, then enable SOTM (`solveMoving`). Use live `aimBias ∈ [-0.85, +0.85]` and `hoodBias ∈ [-1, +1]` to shift within the valid `[rpmMin, rpmMax]` window on the field without regenerating.

---

## 4. Standalone Sources, Reference TeamCode & Calibration Data

### Standalone Pure Java 8 (`shot-engine/java/`)
Zero FTC SDK or TeamCode dependencies — compile cleanly with `javac --release 8 -Xlint:all -Werror`:
- [`ShotTableM7.java`](java/ShotTableM7.java) — O(1) zero-allocation runtime `.bin` loader (`loadFromResource`, `load`, `loadFromFile`) and 3D SOTM solver (`solveStationary`, `solveMoving`).
- [`ShotTableGen.java`](java/ShotTableGen.java) — Offline pure-Java CLI table generator & 3D RK4 self-validator (`org.firstinspires.ftc.teamcode.aim.ShotTableGen`).
- [`BucketShotSolver.java`](java/BucketShotSolver.java) — `<50 ms` on-robot 3D RK4 solver for arbitrary horizontal bucket height/diameter (zero-shot transfer from the same 5 aero parameters, or custom aero via `solveInto` / `ensureBuilt`).

### Verification Suite (`shot-engine/tests/`)
- [`run_shot_engine_tests.sh`](tests/run_shot_engine_tests.sh) & [`ShotEngineCrossRobotTest.java`](tests/ShotEngineCrossRobotTest.java) — Zero-Gradle Java 8 test runner verifying compilation, `--help`, `--verify-zaganos` byte-for-byte match against `data/m7_shot_table.bin`, non-ZAĞANOS fixed-hood direct-drive generation, `ShotTableM7`, and `BucketShotSolver`.

### Reference TeamCode (`shot-engine/reference/`)
> **REFERENCE CODE ONLY — Team #25577 TeamCode integration** (requires FTC SDK / Pedro Pathing / `RobotConstants`).
- [`ShotPhysics.java`](reference/ShotPhysics.java) — Closed-form vacuum ballistic baseline reference used alongside TeamCode `Hood` / `RobotConstants`.
- [`ShotTableM7Builder.java`](reference/ShotTableM7Builder.java) — Control Hub background-thread 3D table builder tied to ZAĞANOS live settings.
- [`AimSolver.java`](reference/AimSolver.java) — Turret-offset kinematics (`xt, yt`), alliance target selection, and `aimTrimDeg`.
- [`FieldGeom.java`](reference/FieldGeom.java) — FTC field & HIVE goal geometry (oblique approach angle budgets).

### ZAĞANOS Example Binary & Calibration Data (`shot-engine/data/`)

| File | Size / Rows | Contents |
|---|---:|---|
| [`m7_shot_table.bin`](data/m7_shot_table.bin) | `513 KB` (`32,760` cells) | ZAĞANOS #25577 competition binary (`FIT_A`) — **reference/verification only; regenerate for your robot!** |
| [`m7_fit_a_static_table.csv`](data/m7_fit_a_static_table.csv) | 86 rows | `FIT_A` static slice (`25–110 in`): `hoodOpt`, `thetaDeg`, `kv`, `etaPct`, `[rpmMin, rpmMid, rpmMax]`, `tofSec`, `entryDeg` |
| [`night_before_69_calibration.csv`](data/night_before_69_calibration.csv) | 127 rows | Complete 62-minute night-before calibration log |
| [`burst_4de4_47in.csv`](data/burst_4de4_47in.csv) | 111 rows | Long-range `47.60″` 4/4 burst in `1.20 s` (`-0.21°..-0.29°` turret error) |
