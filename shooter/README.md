# Flywheel Control (`shooter/`) — FSA + 10-State Erlang HMM + RecoveryFSA

Standalone dead-time flywheel controller (`FsaShooterCore` + `FsaShooter`) and 2-stage automated Tunars (`ShooterTunarOpMode` + optional `BallTunarOpMode`). Zero third-party dependencies, zero external JSON libraries, compiles with **0 warnings against FTC SDK 12.0.0**.

> **Live Shooter Lab (Upload Your Tunar CSVs):** [`https://boobuzz.tunapro.xyz/shooter/`](https://boobuzz.tunapro.xyz/shooter/) · **Whitepaper:** [`../WHITEPAPER.pdf`](../WHITEPAPER.pdf)

---

> **Honest Validation Status (2026-12-27)**
> - **Dec 19 competition-verified baseline:** 6-phase shooter autotuner and FSA+HMM flywheel control verified in Dec 19 competition matches (`167 ms` synthetic recovery vs `479–803 ms` Lambda PI; `-0.5` to `-10.7 RPM` across 126 qual shots down to `8.56 V`).
> - **As of 2026-12-27 (Hardware-Untested):** Dec 24–27 upgrades (`RecoveryFSA` default-ON with `1.0 s` confirm, `BALL_INHIBIT_SEC = 0.45`, cold-spinup & moderate-deficit `pBall` fix, Total Recovery `Simple PIDF`, Servo Hub voltage skip, and Stage 5 in-memory sabotaged-FF `FAULT_TEST`) have **NOT yet been tested on physical hardware** — currently validated on recorded replays and deterministic desk simulations while waiting for our new robot build.

---

## 5-Minute Drop-In Quickstart

### 1. Copy files into `TeamCode`
Copy from [`dropin/`](dropin/):
- [`FsaShooterCore.java`](dropin/FsaShooterCore.java) — pure-Java 8 FSA + 10-state Erlang HMM + `RecoveryFSA` + `Simple PIDF` + zero-dep JSON I/O
- [`FsaShooter.java`](dropin/FsaShooter.java) — standalone FTC SDK wrapper (1- or 2-motor, optional separate encoder port, Servo Hub voltage skip)
- [`ShooterTunarOpMode.java`](dropin/ShooterTunarOpMode.java) — Stage 0–5 system identification & `FAULT_TEST` OpMode
- [`BallTunarOpMode.java`](dropin/BallTunarOpMode.java) — *(optional)* 3–5 shot ball-drop & duration profiler

### 2. Run 2-Stage **Tunar**
1. **Stage 1 — `ShooterTunarOpMode` (~60 s, NO balls or feeder needed):**
   - Edit `MOTOR_1_NAME`, `MOTOR_2_NAME` (`""` for 1-motor), `MOTOR_1_REVERSE`, `MOTOR_2_REVERSE`, `ENCODER_PORT_NAME`, `ENCODER_REVERSE`, `TICKS_PER_REV`, `GEAR_RATIO` (`wheelRevs / encoderRevs`), `WORKING_RPM_MIN`, and `WORKING_RPM_MAX`.
   - Select **Shooter Tunar** on the Driver Station and press **A**.
   - Runs: `MOTOR` (polarity check) -> `FF` (`kS, kV`) -> `PLANT` (`L, b0, tau`) -> `NOISE` -> `VALIDATE` -> **`FAULT_TEST`** (in-memory sabotaged-FF A/B comparing `RecoveryFSA` vs `Simple PIDF`).
   - Saves `/sdcard/FIRST/tunar/shooter_tunar.json` and CSV logs in `/sdcard/FIRST/tunar/`.
2. **Stage 2 — `BallTunarOpMode` *(optional fine-tuning)*:**
   - Out of the box, `FsaShooterCore` uses a physics-scaled ball-drop prior (`0.024 * b0`, clamped `[45, 260] RPM`) and `DelayAligned_DuBall` WriteStamp attenuation.
   - To measure your exact game element, run `BallTunarOpMode` and fire 3–5 shots; it updates `expectedBallDropRpm` and `expectedBallDurSec` in `shooter_tunar.json` in place without overwriting `ShooterTunar` gains.
3. **Upload CSVs to the Web Lab:** Pull `/sdcard/FIRST/tunar/*.csv` via adb or Manage page and upload to [`https://boobuzz.tunapro.xyz/shooter/`](https://boobuzz.tunapro.xyz/shooter/) to inspect plant fit and compare `RecoveryFSA`, `Baseline FSA`, and `Simple PIDF` on your own flywheel!

### 3. Drop into TeleOp / Auto
```java
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

// Inside init():
for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
    hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
}
DcMotorEx m1 = hardwareMap.get(DcMotorEx.class, "shooterL");
DcMotorEx m2 = hardwareMap.get(DcMotorEx.class, "shooterR"); // null for 1-motor
VoltageSensor vs = FsaShooter.selectVoltageSensor(hardwareMap); // skips Servo Hubs

FsaShooter shooter = new FsaShooter(m1, m2, TICKS_PER_REV, vs)
        .setVoltageSensors(hardwareMap.voltageSensor)
        .setDirections(false, true)
        .setGearRatio(GEAR_RATIO)             // MUST match ShooterTunarOpMode
        .setEncoderReversed(ENCODER_REVERSE)  // MUST match ShooterTunarOpMode
        .loadJson();                          // loads /sdcard/FIRST/tunar/shooter_tunar.json

// Inside loop():
shooter.setTargetRpm(1400.0);
shooter.update();

// Emergency Total Recovery fallback (model-free PI + FF):
// shooter.setSimplePidfMode(true);
```

---

## `TICKS_PER_REV` & `GEAR_RATIO` Reference

`wheel_RPM = (encoder_ticks_per_sec / TICKS_PER_REV) * 60.0 * GEAR_RATIO`, where `GEAR_RATIO = wheel_revs / encoder_revs`.

| Encoder / Shaft Setup | `TICKS_PER_REV` | Typical `GEAR_RATIO` |
|---|---:|---|
| REV Through Bore (on flywheel shaft) | `8192.0` | `1.0` (or `encTeeth / wheelTeeth`) |
| Bare goBILDA 5202/5203 or NeveRest 1:1 motor shaft | `28.0` | `motorPulleyTeeth / wheelPulleyTeeth` |
| Cypher / Mag Encoder (1:1 on shaft) | `2048.0` | `1.0` (or `encTeeth / wheelTeeth`) |
| Geared motor output shaft (e.g. goBILDA 3.7:1) | `103.8` | `outputPulleyTeeth / wheelPulleyTeeth` |

---

## Verify Locally (Zero Gradle)

```bash
./shooter/tests/run_java_tests.sh
```
Compiles `FsaShooterCore.java` + `FsaShooterDeskTest.java` with `javac --release 8 -Xlint:all -Werror` and runs **42/42 assertions** (`0 NaN/Inf`), covering 5-robot portability, ZAGANOS A/B burst recovery (`159.9 ms` / `+6.5 RPM` ov vs `219.1 ms` Baseline), sabotaged-FF `RecoveryFSA` vs `Simple PIDF`, cold-spinup 50% belt break (`<= 4.7 RPM`), and JSON round-trip.

Additional calibrated Python simulators live in [`sim/`](sim/) and Dec 19 real match CSVs live in [`data/`](data/).
