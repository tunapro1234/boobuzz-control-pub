package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import java.util.Map;

/**
 * Standalone FTC SDK drop-in wrapper around {@link FsaShooterCore} (zero third-party dependencies,
 * zero {@code org.json} dependency).
 *
 * <p>Features inherited from {@link FsaShooterCore}:
 * <ul>
 *   <li>Time-indexed FSA dead-time predictor (dt-invariant across 20-120+ Hz)</li>
 *   <li>Fast 50 ms raw battery voltage compensation on Feedforward ONLY (skips Servo Hub ADC stalls)</li>
 *   <li>10-state Erlang HMM ball-impact detector with causal {@code DelayAligned_DuBall} stamping</li>
 *   <li>{@code RecoveryFSA} fault auto-repair (default ON with {@code 1.0 s} confirmation) +
 *       {@code BALL_INHIBIT_SEC = 0.45 s} feed-inhibit guard</li>
 *   <li>Total Recovery {@code Simple PIDF} fallback mode via {@link #setSimplePidfMode(boolean)}</li>
 *   <li>16-bit REV Hub signed velocity wrap-around expander</li>
 * </ul>
 *
 * <p>Quick 3-line OpMode usage (remember to enable {@code LynxModule.BulkCachingMode.AUTO} in {@code init()}):
 * <pre>{@code
 * FsaShooter shooter = new FsaShooter(m1, m2, 28.0, FsaShooter.selectVoltageSensor(hardwareMap))
 *         .setDirections(false, true)
 *         .setGearRatio(1.0)
 *         .loadJson();
 * // inside loop():
 * shooter.setTargetRpm(1400);
 * shooter.update(isFeeding);
 * }</pre>
 */
public class FsaShooter {
    public static final String DEFAULT_JSON_PATH = FsaShooterCore.DEFAULT_JSON_PATH;
    private static final double NOMINAL_VOLTAGE = 12.0;
    private static final long VOLTAGE_POLL_NS = 50_000_000L; // 50 ms raw poll, zero LPF
    private static final double WRITE_DEADBAND = 1e-3;

    public enum MotorMask { BOTH, MOTOR1, MOTOR2 }

    private final DcMotorEx motor1;
    private final DcMotorEx motor2;       // null for 1-motor shooters
    private final DcMotorEx encoderMotor; // defaults to motor1; optional separate encoder port
    private final VoltageSensor voltageSensor;
    private final FsaShooterCore core;

    private MotorMask motorMask = MotorMask.BOTH;
    private double lastWritten1 = Double.NaN;
    private double lastWritten2 = Double.NaN;
    private double batteryV = NOMINAL_VOLTAGE;
    private long lastVoltNs = 0L;
    private long lastUpdateNs = 0L;
    private double simClockSec = 0.0;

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

    /** 1-motor constructor (automatically enforces RUN_WITHOUT_ENCODER + FLOAT). */
    public FsaShooter(DcMotorEx motor1, double ticksPerRev, VoltageSensor voltageSensor) {
        this(motor1, null, motor1, ticksPerRev, voltageSensor);
    }

    /** 2-motor constructor (automatically enforces RUN_WITHOUT_ENCODER + FLOAT). */
    public FsaShooter(DcMotorEx motor1, DcMotorEx motor2, double ticksPerRev, VoltageSensor voltageSensor) {
        this(motor1, motor2, motor1, ticksPerRev, voltageSensor);
    }

    /**
     * Full constructor with optional separate encoder port (does NOT alter RunMode or
     * ZeroPowerBehavior on a separate 3rd-port encoder motor).
     */
    public FsaShooter(DcMotorEx motor1, DcMotorEx motor2, DcMotorEx encoderMotor,
                      double ticksPerRev, VoltageSensor voltageSensor) {
        this.motor1 = motor1;
        this.motor2 = motor2;
        this.encoderMotor = (encoderMotor != null) ? encoderMotor : motor1;
        this.voltageSensor = voltageSensor;
        if (motor1 != null) configureMotor(motor1);
        if (motor2 != null) configureMotor(motor2);

        FsaShooterCore.Config c = new FsaShooterCore.Config();
        c.ticksPerRev = Math.max(1.0, ticksPerRev);
        this.core = new FsaShooterCore(c);
        pollVoltage(System.nanoTime());
    }

    private static void configureMotor(DcMotorEx m) {
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    // ---- Fluent configuration API

    public FsaShooter loadJson() {
        return loadJson(DEFAULT_JSON_PATH);
    }

    public FsaShooter loadJson(String path) {
        FsaShooterCore.Config prev = core.config();
        FsaShooterCore.Config loaded = FsaShooterCore.loadFromFile(path);
        // Preserve caller's physical encoder geometry across JSON loads
        loaded.ticksPerRev = prev.ticksPerRev;
        loaded.wheelPerEncoder = prev.wheelPerEncoder;
        loaded.encoderReversed = prev.encoderReversed;
        core.setConfig(loaded);
        return this;
    }

    public FsaShooter setConfig(FsaShooterCore.Config config) {
        if (config != null) {
            FsaShooterCore.Config prev = core.config();
            FsaShooterCore.Config copy = config.copy();
            if (copy.ticksPerRev <= 0.0) copy.ticksPerRev = prev.ticksPerRev;
            if (copy.wheelPerEncoder <= 0.0) copy.wheelPerEncoder = prev.wheelPerEncoder;
            core.setConfig(copy);
        }
        return this;
    }

    public FsaShooter setDirections(boolean motor1Reverse, boolean motor2Reverse) {
        if (motor1 != null) {
            motor1.setDirection(motor1Reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        if (motor2 != null) {
            motor2.setDirection(motor2Reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        lastWritten1 = Double.NaN;
        lastWritten2 = Double.NaN;
        return this;
    }

    public FsaShooter setGearRatio(double wheelPerEncoder) {
        core.config().wheelPerEncoder = wheelPerEncoder > 0.0 ? wheelPerEncoder : 1.0;
        return this;
    }

    public FsaShooter setEncoderReversed(boolean reversed) {
        core.config().encoderReversed = reversed;
        return this;
    }

    public FsaShooter setBallProfile(double dropRpm, double durationSec) {
        return setBallProfile(dropRpm, durationSec, 0.0);
    }

    public FsaShooter setBallProfile(double dropRpm, double durationSec, double calibRpm) {
        core.config().expectedBallDropRpm = Math.max(0.0, dropRpm);
        core.config().ballDurationSec = Range.clip(durationSec, 0.035, 0.250);
        core.config().ballDropCalibRpm = Math.max(0.0, calibRpm);
        return this;
    }

    public FsaShooter setBallDetectionEnabled(boolean enabled) {
        core.setBallDetectionEnabled(enabled);
        return this;
    }

    public FsaShooter setFaultAutoRepairEnabled(boolean enabled) {
        core.setFaultAutoRepairEnabled(enabled);
        return this;
    }

    public FsaShooter setSimplePidfMode(boolean enabled) {
        core.setSimplePidfMode(enabled);
        return this;
    }

    public boolean isSimplePidfMode() { return core.isSimplePidfMode(); }
    public void enableFaultRepairNow() { core.enableFaultRepairNow(); }
    public void disableFaultRepairNow() { core.disableFaultRepairNow(); }

    public FsaShooterCore core() { return core; }
    public FsaShooterCore.Config config() { return core.config(); }
    public String loadStatus() { return core.config().loadStatus(); }

    // ---- Commands

    public void setTargetRpm(double targetRpm) {
        motorMask = MotorMask.BOTH;
        core.setTargetRpm(targetRpm);
    }

    public void setOpenLoopPower(double power) {
        setOpenLoopPower(power, MotorMask.BOTH);
    }

    public void setOpenLoopPower(double power, MotorMask mask) {
        motorMask = mask != null ? mask : MotorMask.BOTH;
        core.setOpenLoopPower(power);
    }

    public void stop() {
        motorMask = MotorMask.BOTH;
        core.stop();
        writePowers(0.0, 0.0, true);
    }

    public void resetController() {
        core.resetController();
    }

    // ---- Update Loop (call once per OpMode loop)

    public void update() {
        update(false);
    }

    /** Pass {@code feeding = true} while feeder/indexer is actively pushing balls into the flywheel. */
    public void update(boolean feeding) {
        long nowNs = System.nanoTime();
        double dt = lastUpdateNs == 0L ? 0.0 : Math.min(0.10, Math.max(0.0, (nowNs - lastUpdateNs) * 1e-9));
        lastUpdateNs = nowNs;
        pollVoltage(nowNs);
        stepHardware(feeding, dt, nowNs * 1e-9);
    }

    /** Deterministic-dt overload for off-robot simulation & desk testing. */
    public void update(boolean feeding, double dtSec) {
        double dt = Math.min(0.10, Math.max(0.0, dtSec));
        simClockSec += dt;
        pollVoltage((long) (simClockSec * 1e9));
        stepHardware(feeding, dt, simClockSec);
    }

    private void stepHardware(boolean feeding, double dt, double nowSec) {
        int encPos = encoderMotor != null ? encoderMotor.getCurrentPosition() : 0;
        double hubVel = encoderMotor != null ? encoderMotor.getVelocity() : 0.0;
        double out = core.update(encPos, hubVel, batteryV, feeding, dt, nowSec);
        double p1 = (core.mode() == FsaShooterCore.Mode.OPEN_LOOP && motorMask == MotorMask.MOTOR2) ? 0.0 : out;
        double p2 = (core.mode() == FsaShooterCore.Mode.OPEN_LOOP && motorMask == MotorMask.MOTOR1) ? 0.0 : out;
        writePowers(p1, p2, false);
    }

    private void pollVoltage(long nowNs) {
        if (lastVoltNs != 0L && nowNs - lastVoltNs < VOLTAGE_POLL_NS) return;
        if (voltageSensor != null) {
            double v = voltageSensor.getVoltage();
            if (Double.isFinite(v) && v > 1.0 && v < 20.0) {
                batteryV = v;
            }
        }
        lastVoltNs = nowNs;
    }

    private void writePowers(double p1, double p2, boolean force) {
        if (motor1 != null && (force || Double.isNaN(lastWritten1) || Math.abs(p1 - lastWritten1) > WRITE_DEADBAND)) {
            motor1.setPower(p1);
            lastWritten1 = p1;
        }
        if (motor2 != null && (force || Double.isNaN(lastWritten2) || Math.abs(p2 - lastWritten2) > WRITE_DEADBAND)) {
            motor2.setPower(p2);
            lastWritten2 = p2;
        }
    }

    // ---- Telemetry getters

    public FsaShooterCore.Mode mode() { return core.mode(); }
    public double rpm() { return core.rpm(); }
    public double rawRpm() { return core.rawRpm(); }
    public double predictedRpm() { return core.predictedRpm(); }
    public double targetRpm() { return core.targetRpm(); }
    public double errorRpm() { return core.errorRpm(); }
    public double power() { return core.power(); }
    public double batteryVoltage() { return core.batteryVoltage(); }
    public boolean isReady() { return core.isReady(); }
    public double ballProbability() { return core.ballProbability(); }
    public double faultProbability() { return core.faultProbability(); }
    public boolean isFaultConfirmed() { return core.isFaultConfirmed(); }
    public boolean isFaultRepairActive() { return core.isFaultRepairActive(); }
    public double estimatedBiasU() { return core.estimatedBiasU(); }
    public double estimatedAccel() { return core.estimatedAccel(); }
    public int shotCount() { return core.shotCount(); }
    public boolean justShot() { return core.justShot(); }
    public void resetShotCount() { core.resetShotCount(); }
}
