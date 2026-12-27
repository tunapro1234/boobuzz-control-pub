# 3D Robust Shot Engine (`shot-engine/`) — `Messi7`

Standalone pure-Java 8 3D RK4 ballistics solver and offline binary lookup table generator (`Messi7Engine` + `Messi7TableGen`). Zero FTC SDK or third-party dependencies, sub-2-microsecond 3D Shoot-on-the-Move (SOTM) runtime solve (`0.0018 ms`), and **3-error robust `FIT_A` hood optimization** (`±25 RPM`, `±1.5°`, `±2.0"`).

> **Live Messi7 Shot Lab (Upload Calibration CSVs):** [`https://boobuzz.tunapro.xyz/shot/`](https://boobuzz.tunapro.xyz/shot/) · **Whitepaper:** [`../WHITEPAPER.pdf`](../WHITEPAPER.pdf)

---

> **Honest Validation Status (2026-12-27)**
> - **Dec 19 competition-verified baseline:** 3D RK4 binary shot table (`M7`) verified in Dec 19 competition matches.
> - **As of 2026-12-27 (Hardware-Untested):** The `Messi7` 3-error robust `FIT_A` table upgrade (`+2.89 pp` Match MC, `+2.40 pp` Harsh MC over legacy M7) has **NOT yet been tested on physical hardware** — currently validated on recorded shot calibration data and deterministic 3D RK4 Monte Carlo simulations while waiting for our new robot build.

---

## 5-Minute Drop-In Quickstart

### 1. Copy the 3 runtime files into `TeamCode`
Copy from [`java/`](java/) (package `org.firstinspires.ftc.teamcode.aim`):
- [`ShotEngine.java`](java/ShotEngine.java) — clean engine interface & `Solution` container
- [`ShotTableM7.java`](java/ShotTableM7.java) — `M7ST v1` binary table reader + trilinear interpolation
- [`Messi7Engine.java`](java/Messi7Engine.java) — runtime stationary & 3D SOTM solver (zero per-loop allocation)

### 2. Fit your robot & regenerate `messi7_shot_table.bin`
> **IMPORTANT:** Do **NOT** copy ZAGANOS's sample [`data/messi7_shot_table.bin`](data/messi7_shot_table.bin) onto another robot! Every launcher has different wheel slip (`kvMax`, `dkv`), hood curve (`theta0`, `thetaSlope`), launch height (`launchZ`), and drag (`cd`).

1. Record 5–6 calibration distances on your robot (distance, hood, RPM, hit/miss) and upload your CSV to [`https://boobuzz.tunapro.xyz/shot/`](https://boobuzz.tunapro.xyz/shot/) to fit your physics parameters and preview your 3-error Monte Carlo hit map.
2. Generate your robot's `messi7_shot_table.bin` (~1.4 s on any desktop JDK):
```bash
javac --release 8 -d /tmp/messi7 shot-engine/java/*.java
java -cp /tmp/messi7 org.firstinspires.ftc.teamcode.aim.Messi7TableGen --help
java -cp /tmp/messi7 org.firstinspires.ftc.teamcode.aim.Messi7TableGen \
    --out TeamCode/src/main/resources/messi7_shot_table.bin
```
3. Place `messi7_shot_table.bin` in `TeamCode/src/main/resources/` (classpath resource) or `/sdcard/FIRST/messi7_shot_table.bin`.

### 3. Solve 3D Shoot-on-the-Move in TeleOp / Auto
```java
import org.firstinspires.ftc.teamcode.aim.Messi7Engine;
import org.firstinspires.ftc.teamcode.aim.ShotEngine;

// Inside init():
Messi7Engine shotEngine = new Messi7Engine();
shotEngine.loadFromResource("/messi7_shot_table.bin"); // or loadFromFile(new File(...))
ShotEngine.Solution sol = new ShotEngine.Solution();

// Inside loop():
// vRadInS > 0 = moving toward goal; vTanInS > 0 = strafing left of goal line
// Pass Double.NaN for hoodOverride to use Messi7's 3-error robust hoodOpt(d)
if (shotEngine.solveInto(distIn, vRadInS, vTanInS, Double.NaN, sol)) {
    shooter.setTargetRpm(sol.rpm);
    turret.setTargetDeg(goalBearingDeg + sol.leadYawDeg, -chassisOmegaDegPerSec);
    hood.setPosition(sol.hood);
}
```

---

## Measured `Messi7` Performance (Desk Suite)

| Check | Result |
|---|---|
| `Check 0` (Hermite crossing vs `dt=0.0001 s` truth) | `max_rpm_err = 0.000001 RPM` |
| `Check 1` (200 interior half-cells, 2D truth) | `mean |err_s| = 0.1278 in`, `p95 = 0.2430 in`, `max = 0.4910 in` |
| `Check 2` (23/23 valid 3D SOTM cases) | `max |err_s| = 0.2146 in`, `max |err_y| = 0.0000 in` |
| Hot-path 3D SOTM solve latency | `0.0018 ms` (zero allocations) |
| Match MC (`±25 RPM, ±1.5°, ±2.0"`) | **`91.26%`** (mid `97.21%`) vs legacy M7 `88.37%` (`+2.89 pp`) |
| Harsh MC (`±40 RPM, ±2.5°, ±3.0"`) | **`72.29%`** (mid `78.94%`) vs legacy M7 `69.89%` (`+2.40 pp`) |

---

## Verify Locally (Zero Gradle)

```bash
./shot-engine/tests/run_shot_engine_tests.sh
```
Compiles all `shot-engine/java/*.java` with `javac --release 8 -Xlint:all -Werror`, regenerates `messi7_shot_table.bin` and verifies byte-for-byte reproducibility against [`data/messi7_shot_table.bin`](data/messi7_shot_table.bin), and runs **16/16 assertions**.
