package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import java.util.Map;

/**
 * Standalone FTC SDK drop-in wrapper around {@link FsaTurretCore} (zero third-party dependencies).
 *
 * <p>Supports BOTH dual/single continuous-rotation servos ({@link FsaTurretCore.ActuatorType#CR_SERVO})
 * and geared DC motor turrets ({@link FsaTurretCore.ActuatorType#DC_MOTOR}) with an external
 * {@link DcMotorEx} encoder port:
 * <ul>
 *   <li>FSA dead-time predictor + C1 {@code Linear-Sqrt} outer loop + derivative-free 2-state ESO/DOB</li>
 *   <li>Parametric {@link TurretFfModel} ({@code LINEAR} vs {@code RATIONAL} BIC + gyro friction coupling)</li>
 *   <li>DC-only {@code 12/vBat} scaling (regulated CR servos skip battery scaling)</li>
 *   <li>1.0 s DOB saturation fault alert ({@link #isFaultAlertActive()}) + Total Recovery
 *       {@code Simple Pos PIDF} fallback ({@link #setSimplePidfMode(boolean)})</li>
 *   <li>Hard soft-limit clamp + cable-rip guard + velocity-checked stall alarm ({@link #isStalled()})</li>
 *   <li>G304.H compliant: never energizes servos/motors during {@code init()} until {@link #update} runs</li>
 * </ul>
 *
 * <p>Quick usage (remember to enable {@code LynxModule.BulkCachingMode.AUTO} in {@code init()}):
 * <pre>{@code
 * FsaTurret turret = FsaTurret.crServo(s1, s2, enc, TICKS_PER_DEG, FsaTurret.selectVoltageSensor(hardwareMap))
 *         .setEncoderReversed(false)
 *         .setSoftLimits(-140.0, 140.0)
 *         .loadJson();
 * // inside loop():
 * turret.update(targetDeg, omegaFfDegS, shooterRpm);
 * }</pre>
 */
public class FsaTurret {
    public static final String DEFAULT_JSON_PATH = FsaTurretCore.DEFAULT_JSON_PATH;
    private static final double NOMINAL_VOLTAGE = 12.0;
    private static final double MIN_VOLTAGE = 8.0;
    private static final double MAX_VOLTAGE = 14.5;
    private static final long VOLTAGE_POLL_NS = 50_000_000L;
    private static final double WRITE_DEADBAND = 4e-4;
    private static final double VEL_FILTER_TAU_SEC = 0.018;

    private final CRServo servo1;
    private final CRServo servo2;
    private final DcMotorEx driveMotor;
    private final DcMotorEx encoder;
    private final VoltageSensor voltageSensor;
    private final FsaTurretCore core;

    private double ticksPerDeg;
    private boolean encoderReversed = false;
    private int zeroTicks;
    private double angleDeg = 0.0;
    private double prevAngleDeg = 0.0;
    private double omegaDegS = 0.0;
    private double rawOmegaDegS = 0.0;
    private double batteryV = NOMINAL_VOLTAGE;
    private double lastWrittenPower = Double.NaN;
    private boolean actuatorCommanded = false;
    private long lastVoltNs = 0L;
    private long lastUpdateNs = 0L;

    /**
     * Picks the Control Hub VoltageSensor and explicitly skips any REV Servo Hub to avoid
     * 250 ms Lynx GetADC stalls.
     */
    public static VoltageSensor selectVoltageSensor(HardwareMap hardwareMap) {
        if (hardwareMap == null) return null;
        VoltageSensor fallback = null;
        for (Map.Entry<String, VoltageSensor> e : hardwareMap.voltageSensor.entrySet()) {
            String name = e.getKey();
            if (name != null && name.contains("Servo Hub")) continue;
            if (name != null && name.contains("Control Hub")) return e.getValue();
            if (fallback == null) fallback = e.getValue();
        }
        return fallback;
    }

    /** Factory for a 1- or 2-CR-servo turret (pass {@code servo2 = null} for single CR servo). */
    public static FsaTurret crServo(CRServo servo1, CRServo servo2, DcMotorEx encoder,
                                    double ticksPerDeg, VoltageSensor voltageSensor) {
        FsaTurretCore.Config c = new FsaTurretCore.Config();
        c.actuatorType = FsaTurretCore.ActuatorType.CR_SERVO;
        return new FsaTurret(servo1, servo2, null, encoder, ticksPerDeg, voltageSensor, c);
    }

    /** Factory for a geared DC motor turret (pass {@code encoder = driveMotor} for built-in encoder). */
    public static FsaTurret dcMotor(DcMotorEx driveMotor, DcMotorEx encoder,
                                    double ticksPerDeg, VoltageSensor voltageSensor) {
        FsaTurretCore.Config c = new FsaTurretCore.Config();
        c.actuatorType = FsaTurretCore.ActuatorType.DC_MOTOR;
        return new FsaTurret(null, null, driveMotor, encoder != null ? encoder : driveMotor,
                ticksPerDeg, voltageSensor, c);
    }

    private FsaTurret(CRServo servo1, CRServo servo2, DcMotorEx driveMotor, DcMotorEx encoder,
                      double ticksPerDeg, VoltageSensor voltageSensor, FsaTurretCore.Config cfg) {
        this.servo1 = servo1;
        this.servo2 = servo2;
        this.driveMotor = driveMotor;
        this.encoder = encoder;
        this.voltageSensor = voltageSensor;
        this.ticksPerDeg = Math.max(1e-6, ticksPerDeg);
        if (driveMotor != null) {
            driveMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            driveMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        this.core = new FsaTurretCore(cfg);
        this.zeroTicks = encoder != null ? encoder.getCurrentPosition() : 0;
        pollVoltage(System.nanoTime());
    }

    // ---- Fluent configuration

    public FsaTurret loadJson() {
        return loadJson(DEFAULT_JSON_PATH);
    }

    public FsaTurret loadJson(String path) {
        FsaTurretCore.Config prev = core.config();
        FsaTurretCore.Config loaded = FsaTurretCore.Config.loadFromFile(path);
        // Keep caller's physical actuator type & configured soft limits if JSON failed to load
        if (loaded.loadStatus == null || !loaded.loadStatus.startsWith("loaded")) {
            loaded.actuatorType = prev.actuatorType;
            loaded.minAngleDeg = prev.minAngleDeg;
            loaded.maxAngleDeg = prev.maxAngleDeg;
        }
        core.setConfig(loaded);
        return this;
    }

    public FsaTurret setConfig(FsaTurretCore.Config config) {
        if (config != null) core.setConfig(config);
        return this;
    }

    public FsaTurret setServoDirections(boolean servo1Reversed, boolean servo2Reversed) {
        if (servo1 != null) {
            servo1.setDirection(servo1Reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        if (servo2 != null) {
            servo2.setDirection(servo2Reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        return this;
    }

    public FsaTurret setMotorReversed(boolean reversed) {
        if (driveMotor != null) {
            driveMotor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        return this;
    }

    public FsaTurret setEncoderReversed(boolean reversed) {
        this.encoderReversed = reversed;
        return this;
    }

    public FsaTurret setTicksPerDeg(double ticksPerDeg) {
        this.ticksPerDeg = Math.max(1e-6, ticksPerDeg);
        return this;
    }

    /** Always set your robot's real physical cable/hard-stop limits! */
    public FsaTurret setSoftLimits(double minAngleDeg, double maxAngleDeg) {
        core.config().minAngleDeg = minAngleDeg;
        core.config().maxAngleDeg = maxAngleDeg;
        return this;
    }

    /** Zeroes the turret encoder at the current mechanical position (call when aligned to 0 deg). */
    public FsaTurret zeroAtCurrentPosition() {
        if (encoder != null) {
            zeroTicks = encoder.getCurrentPosition();
        }
        angleDeg = 0.0;
        prevAngleDeg = 0.0;
        omegaDegS = 0.0;
        rawOmegaDegS = 0.0;
        core.reset(0.0);
        return this;
    }

    public FsaTurret setSimplePidfMode(boolean enabled) {
        core.setSimplePidfMode(enabled);
        return this;
    }

    public boolean isSimplePidfMode() { return core.isSimplePidfMode(); }
    public FsaTurretCore core() { return core; }
    public FsaTurretCore.Config config() { return core.config(); }
    public String loadStatus() { return core.config().loadStatus; }

    // ---- Closed-loop update (call once per OpMode loop)

    public double update(double targetAngleDeg) {
        return update(targetAngleDeg, 0.0, 0.0);
    }

    /**
     * Runs one control tick and drives the turret actuator.
     *
     * @param targetAngleDeg desired turret angle in degrees (clamped to soft limits)
     * @param omegaFfDegS    kinematic angular-rate feedforward ({@code omega_sotm - omega_chassis}, deg/s)
     * @param shooterRpm     live shooter flywheel RPM for gyroscopic friction feedforward (0 if off)
     * @return commanded actuator power in {@code [-maxPower, +maxPower]}
     */
    public double update(double targetAngleDeg, double omegaFfDegS, double shooterRpm) {
        long nowNs = System.nanoTime();
        double dt = lastUpdateNs == 0L ? 0.020 : Math.min(0.20, Math.max(1e-4, (nowNs - lastUpdateNs) * 1e-9));
        lastUpdateNs = nowNs;
        pollVoltage(nowNs);
        readEncoder(dt);

        double u = core.update(dt, angleDeg, omegaDegS, targetAngleDeg, omegaFfDegS, batteryV, shooterRpm);
        writePower(u, false);
        return u;
    }

    /** Commands zero power immediately without losing encoder zero. */
    public void stop() {
        if (actuatorCommanded) {
            writePower(0.0, true);
        }
    }

    private void readEncoder(double dt) {
        if (encoder == null) return;
        int ticks = encoder.getCurrentPosition() - zeroTicks;
        double rawDeg = (encoderReversed ? -ticks : ticks) / ticksPerDeg;
        if (dt > 1e-4 && dt < 0.25) {
            rawOmegaDegS = (rawDeg - prevAngleDeg) / dt;
            double alpha = dt / (VEL_FILTER_TAU_SEC + dt);
            omegaDegS += alpha * (rawOmegaDegS - omegaDegS);
        }
        prevAngleDeg = rawDeg;
        angleDeg = rawDeg;
    }

    private void pollVoltage(long nowNs) {
        if (lastVoltNs != 0L && nowNs - lastVoltNs < VOLTAGE_POLL_NS) return;
        if (voltageSensor != null) {
            double v = voltageSensor.getVoltage();
            if (Double.isFinite(v) && v > 1.0 && v < 20.0) {
                batteryV = Range.clip(v, MIN_VOLTAGE, MAX_VOLTAGE);
            }
        }
        lastVoltNs = nowNs;
    }

    private void writePower(double power, boolean force) {
        double p = Range.clip(Double.isFinite(power) ? power : 0.0, -1.0, 1.0);
        if (!force && actuatorCommanded && !Double.isNaN(lastWrittenPower)
                && Math.abs(p - lastWrittenPower) < WRITE_DEADBAND) {
            return;
        }
        lastWrittenPower = p;
        actuatorCommanded = true;
        if (servo1 != null) servo1.setPower(p);
        if (servo2 != null) servo2.setPower(p);
        if (driveMotor != null) driveMotor.setPower(p);
    }

    // ---- Telemetry getters

    public double angleDeg() { return angleDeg; }
    public double omegaDegS() { return omegaDegS; }
    public double rawOmegaDegS() { return rawOmegaDegS; }
    public double batteryVoltage() { return batteryV; }
    public double lastPower() { return core.lastUMotor(); }
    public double dHat() { return core.dHat(); }
    public boolean isOnTarget() { return core.isOnTarget(angleDeg, omegaDegS); }
    public boolean isStalled() { return core.isStalled(); }
    public boolean isFaultAlertActive() { return core.isFaultAlertActive(); }
    public boolean isEmergencyLimitTripped() { return core.isEmergencyLimitTripped(); }
}
