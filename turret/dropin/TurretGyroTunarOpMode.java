package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Optional Stage-2 Turret Tunar measuring shooter flywheel gyroscopic bearing friction coupling
 * ({@code kSGyroPerKrpm} and {@code kVGyroPerKrpm}).
 *
 * <p>100% standalone (zero dependencies outside {@link TurretFfModel} and {@link FsaTurretCore}).
 * Loads existing {@value FsaTurretCore#DEFAULT_JSON_PATH}, spins your flywheel up to
 * {@link #TARGET_SHOOTER_RPM}, runs a short bidirectional turret speed sweep strictly inside
 * {@code +-SAFE_SWEEP_BOUND}, fits the extra power delta vs. the base {@link TurretFfModel}, and
 * atomically updates {@code turret_tunar.json}.
 *
 * <p>Safety: explicit A confirmation to arm &amp; start, B or Y instant E-stop (stops BOTH shooter
 * and turret immediately), strict {@code +-SAFE_SWEEP_BOUND} limits, {@code BulkCachingMode.AUTO},
 * G304.H compliant (no servo/hood/shooter energization in {@code init()}).
 */
@TeleOp(name = "TurretGyroTunar", group = "Tunar")
public class TurretGyroTunarOpMode extends OpMode {
    // ==================== EDIT THESE HARDWARE & SAFETY CONSTANTS ====================
    private static final FsaTurretCore.ActuatorType ACTUATOR_TYPE = FsaTurretCore.ActuatorType.CR_SERVO;

    // Turret actuator (MUST match TurretTunarOpMode)
    private static final String  SERVO_1_NAME         = "turret1";
    private static final boolean SERVO_1_REVERSE      = false;
    private static final String  SERVO_2_NAME         = "turret2"; // "" for single CR servo
    private static final boolean SERVO_2_REVERSE      = false;
    private static final String  MOTOR_NAME           = "turretMotor";
    private static final boolean MOTOR_REVERSE        = false;
    private static final String  TURRET_ENCODER_NAME  = "turretEncoder";
    private static final boolean TURRET_ENC_REVERSE   = false;
    private static final double  TURRET_TICKS_PER_DEG = 124.6;

    // Shooter flywheel (to induce gyroscopic precession load while slewing turret)
    private static final String  SHOOTER_1_NAME       = "shooter1";
    private static final boolean SHOOTER_1_REVERSE    = false;
    private static final String  SHOOTER_2_NAME       = "shooter2"; // "" for 1-motor shooter
    private static final boolean SHOOTER_2_REVERSE    = true;
    private static final String  SHOOTER_ENC_NAME     = "";         // "" = encoder on SHOOTER_1_NAME
    private static final boolean SHOOTER_ENC_REVERSE  = false;
    private static final double  SHOOTER_TICKS_REV    = 28.0;
    private static final double  SHOOTER_GEAR_RATIO   = 1.0;
    private static final double  TARGET_SHOOTER_RPM   = 1500.0;

    // Safety bounds & optional hood clearance (MUST match TurretTunarOpMode)
    private static final double  SAFE_SWEEP_BOUND     = 120.0;
    private static final double  HARD_ABORT_BOUND     = 132.0;
    private static final String  HOOD_SERVO_NAME      = "";
    private static final double  HOOD_CLEARANCE_POS   = 0.35;
    private static final String  JSON_PATH            = FsaTurretCore.DEFAULT_JSON_PATH;
    // ================================================================================

    private static final double NOMINAL_VOLTAGE = 12.0;
    private static final double MIN_VOLTAGE = 8.0;
    private static final double MAX_VOLTAGE = 14.5;
    private static final double SERVO_DEADBAND = 4e-4;
    private static final double SHOOTER_DEADBAND = 1e-3;
    private static final double VELOCITY_WRAP = 65536.0;
    private static final double[] SWEEP_FRACS = {0.20, 0.42, 0.64, 0.86};

    private enum Stage { IDLE, SPINUP, CENTER, SWEEP, DONE, ABORTED }

    private FsaTurretCore.Config baseConfig;
    private boolean baseConfigValid = false;

    // Hardware
    private CRServo servo1, servo2;
    private DcMotorEx turretMotor;
    private DcMotorEx turretEncoder;
    private DcMotorEx shooter1, shooter2, shooterEncoder;
    private Servo hood;
    private VoltageSensor voltageSensor;
    private boolean actuatorCommanded = false;
    private boolean shooterCommanded = false;
    private double lastWrittenTurretPower = Double.NaN;
    private double lastWrittenShooterPower = Double.NaN;

    // Live sensors + self-contained flywheel RPM hold with 16-bit velocity unwrap
    private int zeroTicks;
    private double angleDeg, omegaDegS, rawOmegaDegS, shooterRpm, batteryV = NOMINAL_VOLTAGE;
    private double prevAngleDeg, prevLoopT = Double.NaN, lastVoltagePollT = -10.0;
    private double currentTurretPower = 0.0;
    private double shooterInteg = 0.0;
    private int shPrevPos;
    private double shPrevSec = Double.NaN, shPosVel = 0.0;

    // State machine
    private Stage stage = Stage.IDLE;
    private double tStage = 0.0, tPhase = 0.0, spinReadySince = Double.NaN;
    private double centerTargetDeg = 0.0;
    private int dirSign = 1;
    private int sweepIdx = 0;
    private double sweepStartT = 0.0;
    private String stageDesc = "ready";
    private String abortReason = "";
    private String saveStatus = "";
    private boolean prevA, prevEstop;

    // Sample buffers
    private final List<Double> steadyWBuf = new ArrayList<>();
    private final List<Double> steadyUBuf = new ArrayList<>();
    private final List<Double> steadyRpmBuf = new ArrayList<>();
    private final List<double[]> gyroPairs = new ArrayList<>(); // {absOmega, deltaU, shooterRpm}
    private double measuredMeanRpm = TARGET_SHOOTER_RPM;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        baseConfig = FsaTurretCore.Config.loadFromFile(JSON_PATH);
        baseConfigValid = baseConfig.loadStatus != null && baseConfig.loadStatus.startsWith("loaded");

        turretEncoder = hardwareMap.get(DcMotorEx.class, TURRET_ENCODER_NAME);
        turretEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        voltageSensor = selectVoltageSensor();

        bindTurretActuator();
        bindShooter();
        if (HOOD_SERVO_NAME != null && !HOOD_SERVO_NAME.trim().isEmpty()) {
            hood = hardwareMap.get(Servo.class, HOOD_SERVO_NAME.trim());
        }

        // G304.H compliant: never energize servos, hood, or shooter during INIT
        actuatorCommanded = false;
        shooterCommanded = false;
        lastWrittenTurretPower = Double.NaN;
        lastWrittenShooterPower = Double.NaN;
        currentTurretPower = 0.0;
        zeroTicks = turretEncoder.getCurrentPosition();
        prevAngleDeg = 0.0;
        angleDeg = 0.0;
        omegaDegS = 0.0;
        rawOmegaDegS = 0.0;
        shooterRpm = 0.0;

        telemetry.setMsTransmissionInterval(100);
        showTelemetry();
    }

    @Override
    public void loop() {
        double t = getRuntime();
        double dt = Double.isNaN(prevLoopT) ? 0.0 : Math.max(0.0, t - prevLoopT);
        prevLoopT = t;

        readSensors(t, dt);

        boolean aEdge = gamepad1.a && !prevA; prevA = gamepad1.a;
        boolean estopDown = gamepad1.b || gamepad1.y;
        boolean estopEdge = estopDown && !prevEstop; prevEstop = estopDown;

        if (estopEdge && stage != Stage.IDLE && stage != Stage.DONE && stage != Stage.ABORTED) {
            abort("E-STOP pressed by driver (B/Y)");
            showTelemetry();
            return;
        }

        if (stage != Stage.IDLE && stage != Stage.DONE && stage != Stage.ABORTED
                && Math.abs(angleDeg) > HARD_ABORT_BOUND) {
            abort(String.format(Locale.US, "Safety abort: angle %.1f deg exceeded +-%.0f deg",
                    angleDeg, HARD_ABORT_BOUND));
            showTelemetry();
            return;
        }

        switch (stage) {
            case IDLE:
            case DONE:
            case ABORTED:
                stopAll(false);
                if (aEdge) startGyroTunar(t);
                break;
            case SPINUP:
                holdShooterRpm(dt);
                writeTurretPower(0.0);
                stepSpinup(t);
                break;
            case CENTER:
                holdShooterRpm(dt);
                stepCenter(t);
                break;
            case SWEEP:
                holdShooterRpm(dt);
                stepSweep(t);
                break;
        }

        showTelemetry();
    }

    @Override
    public void stop() {
        stopAll(true);
    }

    // ==================== Hardware Binding & Control ====================

    private void bindTurretActuator() {
        servo1 = null;
        servo2 = null;
        turretMotor = null;
        if (ACTUATOR_TYPE == FsaTurretCore.ActuatorType.DC_MOTOR) {
            if (hardwareMap.dcMotor.contains(MOTOR_NAME)) {
                turretMotor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
                turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                turretMotor.setDirection(MOTOR_REVERSE
                        ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            }
        } else {
            if (hardwareMap.crservo.contains(SERVO_1_NAME)) {
                servo1 = hardwareMap.get(CRServo.class, SERVO_1_NAME);
                servo1.setDirection(SERVO_1_REVERSE
                        ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            }
            if (SERVO_2_NAME != null && !SERVO_2_NAME.trim().isEmpty()
                    && hardwareMap.crservo.contains(SERVO_2_NAME.trim())) {
                servo2 = hardwareMap.get(CRServo.class, SERVO_2_NAME.trim());
                servo2.setDirection(SERVO_2_REVERSE
                        ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            }
        }
    }

    private void bindShooter() {
        shooter1 = hardwareMap.dcMotor.contains(SHOOTER_1_NAME)
                ? hardwareMap.get(DcMotorEx.class, SHOOTER_1_NAME) : null;
        shooter2 = (SHOOTER_2_NAME != null && !SHOOTER_2_NAME.trim().isEmpty()
                && hardwareMap.dcMotor.contains(SHOOTER_2_NAME.trim()))
                ? hardwareMap.get(DcMotorEx.class, SHOOTER_2_NAME.trim()) : null;
        shooterEncoder = (SHOOTER_ENC_NAME != null && !SHOOTER_ENC_NAME.trim().isEmpty()
                && hardwareMap.dcMotor.contains(SHOOTER_ENC_NAME.trim()))
                ? hardwareMap.get(DcMotorEx.class, SHOOTER_ENC_NAME.trim()) : shooter1;
        if (shooter1 != null) {
            shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            shooter1.setDirection(SHOOTER_1_REVERSE
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        if (shooter2 != null) {
            shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            shooter2.setDirection(SHOOTER_2_REVERSE
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
    }

    /** Prefers Control Hub and skips Servo Hub to avoid 250 ms Lynx GetADC stalls. */
    private VoltageSensor selectVoltageSensor() {
        VoltageSensor fallback = null;
        for (Map.Entry<String, VoltageSensor> e : hardwareMap.voltageSensor.entrySet()) {
            String name = e.getKey();
            if (name != null && name.contains("Servo Hub")) continue;
            if (name != null && name.contains("Control Hub")) return e.getValue();
            if (fallback == null) fallback = e.getValue();
        }
        return fallback;
    }

    private void readSensors(double t, double dt) {
        int ticks = turretEncoder.getCurrentPosition() - zeroTicks;
        double rawDeg = (TURRET_ENC_REVERSE ? -ticks : ticks) / TURRET_TICKS_PER_DEG;
        if (dt > 1e-4 && dt < 0.25) {
            rawOmegaDegS = (rawDeg - prevAngleDeg) / dt;
            double alpha = dt / (0.018 + dt);
            omegaDegS += alpha * (rawOmegaDegS - omegaDegS);
        }
        prevAngleDeg = rawDeg;
        angleDeg = rawDeg;

        if (voltageSensor != null && (t - lastVoltagePollT) >= 0.050) {
            double v = voltageSensor.getVoltage();
            if (Double.isFinite(v) && v > 1.0) {
                batteryV = Range.clip(v, MIN_VOLTAGE, MAX_VOLTAGE);
            }
            lastVoltagePollT = t;
        }

        if (shooterEncoder != null) {
            int pos = shooterEncoder.getCurrentPosition();
            double hubVel = shooterEncoder.getVelocity();
            double el = t - shPrevSec;
            if (Double.isNaN(el) || el < 0.0 || el > 0.25) {
                shPrevPos = pos;
                shPrevSec = t;
                shPosVel = hubVel;
            } else if (el >= 0.050) {
                double rawPosVel = (pos - shPrevPos) / el;
                shPosVel = (Math.abs(rawPosVel - shPosVel) > 0.5 * VELOCITY_WRAP)
                        ? rawPosVel : (0.70 * rawPosVel + 0.30 * shPosVel);
                shPrevPos = pos;
                shPrevSec = t;
            }
            double velTicks = hubVel + VELOCITY_WRAP * Math.round((shPosVel - hubVel) / VELOCITY_WRAP);
            double rawRpm = (SHOOTER_ENC_REVERSE ? -1.0 : 1.0)
                    * velTicks * 60.0 / Math.max(1.0, SHOOTER_TICKS_REV) * SHOOTER_GEAR_RATIO;
            if (dt > 0.0 && dt < 0.10) {
                shooterRpm += (dt / (0.028 + dt)) * (rawRpm - shooterRpm);
            } else {
                shooterRpm = rawRpm;
            }
        }
    }

    /** Self-contained gentle PI flywheel hold (no shooter JSON dependency required). */
    private void holdShooterRpm(double dt) {
        if (shooter1 == null) return;
        double err = TARGET_SHOOTER_RPM - shooterRpm;
        double kP = 0.0012;
        double kI = 0.0018;
        double pwr = Range.clip(0.15 + kP * err + kI * shooterInteg, 0.0, 1.0);
        if (!(pwr >= 1.0 && err > 0.0) && !(pwr <= 0.0 && err < 0.0)) {
            shooterInteg = Range.clip(shooterInteg + err * dt, -0.50 / kI, 0.85 / kI);
        }
        writeShooterPower(pwr, false);
    }

    private void writeShooterPower(double power, boolean force) {
        double p = Range.clip(Double.isFinite(power) ? power : 0.0, 0.0, 1.0);
        if (!force && shooterCommanded && !Double.isNaN(lastWrittenShooterPower)
                && Math.abs(p - lastWrittenShooterPower) < SHOOTER_DEADBAND) {
            return;
        }
        lastWrittenShooterPower = p;
        shooterCommanded = true;
        if (shooter1 != null) shooter1.setPower(p);
        if (shooter2 != null) shooter2.setPower(p);
    }

    private double vScale() {
        return (ACTUATOR_TYPE == FsaTurretCore.ActuatorType.DC_MOTOR)
                ? (NOMINAL_VOLTAGE / Range.clip(batteryV, MIN_VOLTAGE, MAX_VOLTAGE))
                : 1.0;
    }

    private void writeTurretPowerU12(double u12) {
        writeTurretPower(u12 * vScale(), false);
    }

    private void writeTurretPower(double power) {
        writeTurretPower(power, false);
    }

    private void writeTurretPower(double power, boolean force) {
        double p = Range.clip(Double.isFinite(power) ? power : 0.0, -1.0, 1.0);
        currentTurretPower = p;
        if (!force && actuatorCommanded && !Double.isNaN(lastWrittenTurretPower)
                && Math.abs(p - lastWrittenTurretPower) < SERVO_DEADBAND) {
            return;
        }
        lastWrittenTurretPower = p;
        actuatorCommanded = true;
        if (servo1 != null) servo1.setPower(p);
        if (servo2 != null) servo2.setPower(p);
        if (turretMotor != null) turretMotor.setPower(p);
    }

    private void stopAll(boolean force) {
        if (actuatorCommanded) writeTurretPower(0.0, force);
        if (shooterCommanded) writeShooterPower(0.0, force);
        shooterInteg = 0.0;
    }

    // ==================== Pipeline Stages ====================

    private void startGyroTunar(double t) {
        if (!baseConfigValid) {
            abort("Base turret_tunar.json missing -> run TurretTunar first!");
            return;
        }
        if (ACTUATOR_TYPE == FsaTurretCore.ActuatorType.CR_SERVO && servo1 == null) {
            abort("CR servo '" + SERVO_1_NAME + "' not found in hardwareMap");
            return;
        }
        if (ACTUATOR_TYPE == FsaTurretCore.ActuatorType.DC_MOTOR && turretMotor == null) {
            abort("DC motor '" + MOTOR_NAME + "' not found in hardwareMap");
            return;
        }
        if (shooter1 == null) {
            abort("Shooter motor '" + SHOOTER_1_NAME + "' not found in hardwareMap");
            return;
        }
        if (hood != null) {
            hood.setPosition(Range.clip(HOOD_CLEARANCE_POS, 0.0, 1.0));
        }
        gyroPairs.clear();
        shooterInteg = 0.0;
        spinReadySince = Double.NaN;
        dirSign = 1;
        sweepIdx = 0;
        saveStatus = "";
        enter(Stage.SPINUP, t, String.format(Locale.US, "spinning shooter to %.0f RPM", TARGET_SHOOTER_RPM));
    }

    private double sweepStartPos(int dir) {
        return -dir * Math.min(95.0, SAFE_SWEEP_BOUND * 0.68);
    }

    private void stepSpinup(double t) {
        if (Math.abs(TARGET_SHOOTER_RPM - shooterRpm) <= 60.0) {
            if (Double.isNaN(spinReadySince)) spinReadySince = t;
            if (t - spinReadySince >= 0.60) {
                startCenter(t, sweepStartPos(1), "positioning for gyro sweep (+)");
            }
        } else {
            spinReadySince = Double.NaN;
            if (t - tStage > 8.0) {
                abort(String.format(Locale.US, "Shooter failed to reach %.0f RPM (got %.0f)",
                        TARGET_SHOOTER_RPM, shooterRpm));
            }
        }
    }

    private void startCenter(double t, double targetDeg, String desc) {
        centerTargetDeg = Range.clip(targetDeg, -SAFE_SWEEP_BOUND + 20.0, SAFE_SWEEP_BOUND - 20.0);
        enter(Stage.CENTER, t, desc);
    }

    private void stepCenter(double t) {
        double err = centerTargetDeg - angleDeg;
        if (Math.abs(err) <= 4.0 && Math.abs(omegaDegS) < 20.0) {
            writeTurretPower(0.0);
            if (t - tPhase >= 0.22) {
                beginSweepLevel(t);
            }
            return;
        }
        tPhase = t;
        if (t - tStage > 5.0) {
            abort(String.format(Locale.US, "Center timeout at %.1f deg", angleDeg));
            return;
        }
        double uMag = Range.clip(0.10 + 0.005 * Math.abs(err), 0.10, 0.34);
        writeTurretPowerU12(Math.copySign(uMag, err));
    }

    private void beginSweepLevel(double t) {
        double uBreak = baseConfig.ffModel.breakoutPower(dirSign, 0.0);
        double uCmd = Range.clip(uBreak + SWEEP_FRACS[sweepIdx] * (0.92 - uBreak), uBreak + 0.05, 0.92);
        sweepStartT = t;
        steadyWBuf.clear();
        steadyUBuf.clear();
        steadyRpmBuf.clear();
        enter(Stage.SWEEP, t, String.format(Locale.US, "gyro sweep (%s) %d/%d u=%.2f",
                dirSign > 0 ? "+" : "-", sweepIdx + 1, SWEEP_FRACS.length, uCmd));
        writeTurretPowerU12(dirSign * uCmd);
    }

    private void stepSweep(double t) {
        double el = t - sweepStartT;
        boolean nearEdge = (dirSign > 0 && angleDeg >= SAFE_SWEEP_BOUND - 18.0)
                || (dirSign < 0 && angleDeg <= -SAFE_SWEEP_BOUND + 18.0);

        if (el >= 0.22) {
            steadyWBuf.add(dirSign * rawOmegaDegS);
            steadyUBuf.add(Math.abs(currentTurretPower / vScale()));
            steadyRpmBuf.add(shooterRpm);
        }

        if (el < 0.55 && !nearEdge) return;

        writeTurretPower(0.0);
        if (steadyWBuf.size() >= 4) {
            double avgW = mean(steadyWBuf);
            double avgU = mean(steadyUBuf);
            double avgRpm = mean(steadyRpmBuf);
            if (avgW > Math.max(15.0, baseConfig.ffModel.minMoveSpeed(dirSign))) {
                double baseU = Math.abs(baseConfig.ffModel.powerForSpeed(dirSign * avgW, 0.0));
                double deltaU = avgU - baseU;
                gyroPairs.add(new double[]{avgW, deltaU, avgRpm});
            }
        }

        sweepIdx++;
        if (sweepIdx < SWEEP_FRACS.length) {
            startCenter(t, sweepStartPos(dirSign),
                    String.format(Locale.US, "re-centering for gyro sweep (%s) %d/%d",
                            dirSign > 0 ? "+" : "-", sweepIdx + 1, SWEEP_FRACS.length));
        } else if (dirSign > 0) {
            dirSign = -1;
            sweepIdx = 0;
            startCenter(t, sweepStartPos(-1), "positioning for gyro sweep (-)");
        } else {
            fitAndSaveGyroCoupling(t);
        }
    }

    private void fitAndSaveGyroCoupling(double t) {
        stopAll(true);
        if (gyroPairs.size() < 3) {
            abort("Too few valid gyro sweep samples (" + gyroPairs.size() + ")");
            return;
        }
        int n = gyroPairs.size();
        double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0, sumRpm = 0.0;
        for (double[] p : gyroPairs) {
            double w = p[0];
            double du = p[1];
            sx += w; sy += du; sxx += w * w; sxy += w * du;
            sumRpm += p[2];
        }
        measuredMeanRpm = Math.max(200.0, sumRpm / n);
        double krpm = measuredMeanRpm / 1000.0;

        double den = n * sxx - sx * sx;
        double dKS, dKV;
        if (Math.abs(den) < 1e-12) {
            dKS = Math.max(0.0, sy / n);
            dKV = 0.0;
        } else {
            dKV = (n * sxy - sx * sy) / den;
            dKS = (sy - dKV * sx) / n;
            if (dKS < 0.0) {
                dKS = 0.0;
                dKV = sxx > 1e-12 ? Math.max(0.0, sxy / sxx) : 0.0;
            }
            if (dKV < 0.0) {
                dKV = 0.0;
                dKS = Math.max(0.0, sy / n);
            }
        }

        baseConfig.ffModel.kSGyroPerKrpm = Range.clip(dKS / krpm, 0.0, 0.15);
        baseConfig.ffModel.kVGyroPerKrpm = Range.clip(dKV / krpm, 0.0, 0.002);

        boolean ok = baseConfig.saveToFile(JSON_PATH);
        saveStatus = (ok ? "UPDATED -> " : "SAVE FAIL -> ") + JSON_PATH;
        enter(Stage.DONE, t, "complete");
    }

    // ==================== Driver Station Telemetry ====================

    private void showTelemetry() {
        if (stage == Stage.DONE) {
            telemetry.addData("Status", String.format(Locale.US, "DONE @ %.0f RPM (%d pts)",
                    measuredMeanRpm, gyroPairs.size()));
            telemetry.addData("GyroFF", String.format(Locale.US,
                    "kSGyro=%.5f/kRPM  kVGyro=%.7f/kRPM",
                    baseConfig.ffModel.kSGyroPerKrpm, baseConfig.ffModel.kVGyroPerKrpm));
            telemetry.addData("JSON", saveStatus);
            telemetry.update();
            return;
        }
        if (stage == Stage.ABORTED) {
            telemetry.addData("Status", "ABORTED");
            telemetry.addData("Reason", abortReason);
            telemetry.addData("Action", "Fix issue, then press A to retry");
            telemetry.update();
            return;
        }
        telemetry.addData("Stage", stage.name() + " - " + stageDesc);
        telemetry.addData("Live", String.format(Locale.US,
                "ang=%.1f deg vel=%.0f deg/s | shooter=%.0f RPM | V=%.1f",
                angleDeg, omegaDegS, shooterRpm, batteryV));
        telemetry.addData("BaseJSON", baseConfig != null ? baseConfig.loadStatus : "none");
        telemetry.addData("Action", stage == Stage.IDLE
                ? "Clear flywheel! Align FRONT, press A to start TurretGyroTunar"
                : "Running... Press B or Y for instant E-STOP (stops turret + shooter)");
        telemetry.update();
    }

    private void enter(Stage s, double t, String desc) {
        stage = s;
        tStage = t;
        tPhase = t;
        stageDesc = desc;
    }

    private void abort(String reason) {
        stopAll(true);
        stage = Stage.ABORTED;
        abortReason = reason;
    }

    private static double mean(List<Double> vals) {
        if (vals.isEmpty()) return 0.0;
        double s = 0.0;
        for (double v : vals) s += v;
        return s / vals.size();
    }
}
