# Turret Control (`turret/`) — Cascade Linear-Sqrt + ESO/DOB + BIC FF

Standalone drop-in turret controller (`TurretFfModel` + `FsaTurretCore` + `FsaTurret`) supporting **both DC motors and continuous-rotation (CR) servos**, paired with 2-stage automated Tunars (`TurretTunarOpMode` + optional `TurretGyroTunarOpMode`). Zero external dependencies, compiles with **0 warnings against FTC SDK 12.0.0**.

> **Live Turret Lab (Upload Your Tunar CSVs):** [`https://boobuzz.tunapro.xyz/turret/`](https://boobuzz.tunapro.xyz/turret/) · **Whitepaper:** [`../WHITEPAPER.pdf`](../WHITEPAPER.pdf)

---

> **Honest Validation Status (2026-12-27)**
> - **Dec 19 competition-verified baseline:** CR-servo cascade+DOB + rational FF turret control was verified in Dec 19 competition matches (`0.95–1.23 s` on `170°–217°` live steps, `0.00°–0.05°` overshoot).
> - **As of 2026-12-27 (Hardware-Untested):** Dec 24–27 upgrades (`FsaTurretCore` C1 `Linear-Sqrt` outer loop, `TurretFfModel` `LINEAR` vs `RATIONAL` BIC + Gall's Law + gyro coupling, `1.0 s` DOB saturation fault alert, Total Recovery `Simple Pos PIDF`, unified DC & CR drop-in wrapper, and Stage 5 `FAULT_TEST`) have **NOT yet been tested on physical hardware** — currently validated on recorded replays and deterministic 1 kHz desk simulations while waiting for our new robot build.

---

> **CRITICAL SAFETY WARNING — Set Physical Soft Stops FIRST**
> Before running `TurretTunarOpMode` on any robot, set `SAFE_SWEEP_BOUND_DEG` and `HARD_ABORT_BOUND_DEG` strictly inside your physical cable-wrap / hard-stop limits, and verify your hood clears the turret across the entire sweep. Never run a turret Tunar with unverified bounds.

---

## 5-Minute Drop-In Quickstart

### 1. Copy files into `TeamCode`
Copy from [`dropin/`](dropin/):
- [`TurretFfModel.java`](dropin/TurretFfModel.java) — `LINEAR` vs `RATIONAL` BIC + Gall's Law feedforward selection + gyroscopic friction coupling (no `POWER` curve)
- [`FsaTurretCore.java`](dropin/FsaTurretCore.java) — pure-Java 8 FSA predictor + C1 `Linear-Sqrt` outer loop + 2-state ESO/DOB + `1.0 s` DOB alert + `Simple Pos PIDF` + cable-rip guard + DC-only `12/vBat` scaling
- [`FsaTurret.java`](dropin/FsaTurret.java) — standalone FTC SDK wrapper for `CR_SERVO` (1 or 2 servos) or `DC_MOTOR` + encoder + Servo Hub voltage skip
- [`TurretTunarOpMode.java`](dropin/TurretTunarOpMode.java) — Stage 0–5 system identification & Stage 5 in-memory sabotaged-FF `FAULT_TEST`
- [`TurretGyroTunarOpMode.java`](dropin/TurretGyroTunarOpMode.java) — *(optional)* flywheel-spin gyroscopic friction coupling stage (zero cross-module deps)

### 2. Run 2-Stage **Tunar**
1. **Stage 1 — `TurretTunarOpMode` (~45–60 s):**
   - Configure `ACTUATOR_TYPE` (`CR_SERVO` or `DC_MOTOR`), hardware names, encoder `TICKS_PER_TURRET_DEG`, `SAFE_SWEEP_BOUND_DEG`, `HARD_ABORT_BOUND_DEG`, and optional `HOOD_SERVO_NAME` clearance position.
   - Select **Turret Tunar** on the Driver Station, verify zero position is centered, and press **A**.
   - Identifies deadband/stiction, sweeps velocities to fit `LINEAR` vs `RATIONAL` via BIC + Gall's Law, identifies delay $L$ and acceleration $b_0$, validates step tracking, and runs Stage 5 **`FAULT_TEST`** (in-memory sabotaged-FF A/B comparing `Cascade+DOB` vs `Simple Pos PIDF`).
   - Saves `/sdcard/FIRST/tunar/turret_tunar.json` and CSV logs in `/sdcard/FIRST/tunar/`.
2. **Stage 2 — `TurretGyroTunarOpMode` *(optional, for turret-mounted flywheels)*:**
   - Spins your flywheel across target RPM steps while sweeping the turret to fit gyroscopic bearing friction shift and updates `turret_tunar.json` in place.
3. **Upload CSVs to the Web Lab:** Pull `/sdcard/FIRST/tunar/*.csv` and upload to [`https://boobuzz.tunapro.xyz/turret/`](https://boobuzz.tunapro.xyz/turret/) to inspect `LINEAR` vs `RATIONAL` FF fit and compare `Cascade+DOB` vs `Simple Pos PIDF` on your own turret!

### 3. Drop into TeleOp / Auto
```java
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

// Inside init():
for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
    hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
}
DcMotorEx motor = hardwareMap.get(DcMotorEx.class, "turretMotor");
VoltageSensor vs = FsaTurret.selectVoltageSensor(hardwareMap);

FsaTurret turret = FsaTurret.dcMotor(motor, motor, TICKS_PER_TURRET_DEG, vs)
        .setLimits(-160.0, 160.0)
        .loadJson(); // loads /sdcard/FIRST/tunar/turret_tunar.json

// Inside loop():
turret.setTargetDeg(desiredYawDeg, -chassisOmegaDegPerSec); // -omega_robot FF
turret.update();

// Monitor DOB saturation fault alert (1.0 s sustained):
// if (turret.isFaultAlertActive()) gamepad1.rumble(200);
// Emergency Total Recovery fallback:
// turret.setSimplePidfMode(true);
```

---

## Verify Locally (Zero Gradle)

```bash
./turret/tests/run_turret_tests.sh
```
Compiles `TurretFfModel.java`, `FsaTurretCore.java`, and `FsaTurretDeskTest.java` with `javac --release 8 -Xlint:all -Werror` and runs **50/50 assertions** (`0 NaN/Inf`), covering DC (`90°` `0.439 s`/`0.00°` ov, `180°` `0.674 s`/`0.00°` ov, `180°/s` spin `0.180°` vs `21.90°`), Axon CR (`50.3x` RATIONAL RMSE gain, `90°` `0.489 s`/`0.03°` ov), SWYFT deadband stability, 1-of-2 dead CR servo DOB (`0.03°` vs `4.72°` PIDF), `1.0 s` DOB fault alert (`1.09 s` fire, `2.21 s` auto-clear), and JSON round-trip.

Dec 19 real CR-servo match & step CSVs live in [`data/`](data/).
