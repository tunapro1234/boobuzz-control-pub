# Collision-Aware Localization (`localizer/`) — `PoseGuard` + `AdaptiveEkf`

Standalone Pinpoint I2C glitch guard (`PoseGuard`), pure-Java 8 3-state collision-aware Adaptive EKF (`AdaptiveEkf`), and clean Pedro Pathing 3 + Limelight 3A drop-in integration (`LimelightPose` + `EkfLocalizer`). Compiles with **0 warnings against FTC SDK 12.0.0 + Pedro Pathing 3.0.2**.

> **Match Replay & Pose Dash:** [`https://boobuzz.tunapro.xyz/matches/`](https://boobuzz.tunapro.xyz/matches/) · **Whitepaper:** [`../WHITEPAPER.pdf`](../WHITEPAPER.pdf)

---

> **Honest Validation Status (2026-12-27)**
> - **Dec 19 competition-verified baseline:** `PoseGuard` and passive `LimelightPose` observation were logged across 24 competition and practice sessions.
> - **As of 2026-12-27 (Hardware-Untested):** The closed-loop `AdaptiveEkf` (64-entry latency buffer, 3-channel adaptive Q, 4-factor adaptive Limelight R, 1-tag M3g heading freeze) and Pedro Pathing 3 `EkfLocalizer` integration have **NOT yet been tested live on physical hardware** — currently validated on recorded match CSV replays and deterministic desk simulations while waiting for our new robot build.

---

## Key Features

- **Zero I2C vision writes back to Pinpoint:** `AdaptiveEkf` predicts from SE(2) Pinpoint deltas in the EKF heading frame; only explicit `setPose(...)` writes to Pinpoint over I2C.
- **64-entry latency ring buffer (~1.3 s at 50 Hz):** Evaluates Limelight frames at `t_cap = t_now - clamp(capture + targeting + stale + 5 ms, 0, 250 ms)` and rejects frames captured before `resetPose`.
- **3-Channel Adaptive Covariance Inflation ($Q$):**
  1. **Ch1 (`PoseGuard` health):** Soft-inflates on `COAST` (`<= 4.5"`), hard-inflates on `LOST` (`+15"/+20°`).
  2. **Ch2 (80 ms kinematic impact detector):** Detects sudden impacts (`> 480 in/s^2` or `> 3000 deg/s^2`, `0.4 s` cooldown) and soft-inflates covariance.
  3. **Ch3 (2-frame mutual-agreement moving CUSUM):** Rejects 100% of single outliers; if 2 consecutive rejected 2+tag M3a frames (`0.06–0.80 s` apart) agree after rotating odometry displacement into the candidate heading frame, hard-inflates and recovers cleanly even under `+25"/+45°` collision error while moving.
- **4-Factor Adaptive Limelight Measurement Noise ($R$):** Scales $\sigma_{xy}$ and $\sigma_\theta$ smoothly by (1) tag count (`1/2/3+`), (2) tag distance, (3) camera frame edge/corner fraction, and (4) exponentially-decayed ~150 ms recent chassis linear & angular speed.
- **1-Tag M3g Heading Freeze:** Unambiguous 1-tag frames update XY via gyro-locked M3g while strictly zeroing the heading Kalman gain row so cross-covariance $P_{02}, P_{12}$ never alters heading or $P_{22}$.

---

## 5-Minute Drop-In Quickstart (Pedro Pathing 3 + Pinpoint + Limelight 3A)

### 1. Copy files into `TeamCode`
Copy from [`java/`](java/) (package `org.firstinspires.ftc.teamcode.localizers`):
- [`PoseGuard.java`](java/PoseGuard.java) — pure Java 8 Pinpoint I2C glitch & frozen-frame filter
- [`AdaptiveEkf.java`](java/AdaptiveEkf.java) — pure Java 8 3-state Adaptive EKF
- [`LimelightPose.java`](java/LimelightPose.java) — Limelight 3A observer & `EkfFrame` extractor (set camera-to-robot mount offset in the **Limelight Web UI only**, never in Java)
- [`EkfLocalizer.java`](java/EkfLocalizer.java) — Pedro Pathing 3 `Localizer` wrapping `PinpointLocalizer` + `PoseGuard` + `AdaptiveEkf`

### 2. Wire into your Pedro Pathing 3 `Follower`
```java
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.PinpointConfig;
import org.firstinspires.ftc.teamcode.localizers.EkfLocalizer;
import org.firstinspires.ftc.teamcode.localizers.LimelightPose;

// Inside init():
EkfLocalizer localizer = new EkfLocalizer(hardwareMap, pinpointConfig);
LimelightPose vision = new LimelightPose(hardwareMap, LimelightPose.Alliance.RED);
// Pass `localizer` into your Pedro Pathing 3 FollowerBuilder as the Localizer!
// Keep EkfLocalizer.allowInAuto = false until bench & field validated.

// Inside loop() (after follower.update() calls localizer.update()):
long nowNs = System.nanoTime();
Pose p = localizer.pose();
Velocity v = localizer.velocity();
double speedInS = Math.hypot(v.vx, v.vy);
double turnDegS = Math.toDegrees(v.omega);
boolean poseLost = !localizer.poseGuard().valid();

vision.update(p.x(), p.y(), p.heading(), speedInS, turnDegS, poseLost, nowNs);
if (!isAuto || EkfLocalizer.allowInAuto) {
    localizer.feedVision(vision.lastEkfFrame(), nowNs);
}

// Live A/B toggle (switches cleanly between AdaptiveEkf and guarded Pinpoint):
// EkfLocalizer.ekfEnabled = false;
```

---

## Verify Locally (Zero Gradle)

```bash
./localizer/tests/run_localizer_tests.sh
```
Compiles `PoseGuard.java`, `AdaptiveEkf.java`, and `AdaptiveEkfDeskTest.java` with `javac --release 8 -Xlint:all -Werror` (no FTC SDK or Pedro jars needed) and runs **19/19 assertions** (`0 NaN/Inf` across 10,000 adversarial steps).
