package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Optional Stage-2 Real-Ball Calibration OpMode ("BallTunar"):
 * Measures your robot's exact ball-impact RPM drop and contact duration from 5 live shots,
 * then updates ONLY {@code expectedBallDropRpm}, {@code ballDropCalibRpm}, and
 * {@code ballDurationSec} in {@value FsaShooterCore#DEFAULT_JSON_PATH} while preserving all
 * Stage-1 gains from {@link ShooterTunarOpMode}.
 *
 * <p>NOTE: Completely optional! {@link FsaShooterCore} already works out of the box using causal
 * {@code DelayAligned_DuBall} + physics inertia auto-drop ({@code clip(0.024 * plantAccel, 45, 260)}).
 * Run {@link ShooterTunarOpMode} FIRST -- saving is blocked if {@code shooter_tunar.json} does not
 * exist or cannot be parsed.
 *
 * <p>Controls:
 * <ul>
 *   <li>A            - Start / re-measure</li>
 *   <li>Right Bumper - Feed 1 ball while flywheel is settled (auto-cuts on ball dip)</li>
 *   <li>X            - Save early once at least 1 shot is recorded</li>
 *   <li>B or Y       - Instant E-stop (stops flywheel, cuts feeder, closes gate)</li>
 * </ul>
 */
@TeleOp(name = "BallTunar", group = "Tunar")
public class BallTunarOpMode extends OpMode {
    // ==================== EDIT THESE HARDWARE CONSTANTS ====================
    private static final String  MOTOR_1_NAME      = "shooter1";
    private static final boolean MOTOR_1_REVERSE   = false;
    private static final String  MOTOR_2_NAME      = "shooter2"; // "" for 1-motor shooter
    private static final boolean MOTOR_2_REVERSE   = true;
    private static final String  ENCODER_PORT_NAME = "";         // "" = encoder on MOTOR_1_NAME
    private static final boolean ENCODER_REVERSE   = false;
    private static final double  TICKS_PER_REV     = 28.0;       // MUST match ShooterTunarOpMode
    private static final double  GEAR_RATIO        = 1.0;        // MUST match ShooterTunarOpMode

    // Optional feeder motor/CRServo, gate servo, and hood servo (leave "" for hand-feed)
    private static final String  FEEDER_NAME       = "";         // "" = hand-feed; or DcMotor/CRServo name
    private static final boolean FEEDER_REVERSE    = false;
    private static final double  FEEDER_POWER      = 0.80;
    private static final String  GATE_SERVO_NAME   = "";         // "" = no gate servo
    private static final double  GATE_OPEN_POS     = 0.70;
    private static final double  GATE_CLOSED_POS   = 0.20;
    private static final String  HOOD_SERVO_NAME   = "";         // "" = no adjustable hood
    private static final double  SAFE_HOOD_POS     = 0.20;

    private static final double  TARGET_RPM        = 1200.0;
    private static final int     TARGET_SHOTS      = 5;
    private static final String  JSON_PATH         = FsaShooterCore.DEFAULT_JSON_PATH;
    // =======================================================================

    private static final double NOMINAL_VOLTAGE = 12.0;
    private static final double MIN_VOLTAGE = 9.0;
    private static final double MAX_VOLTAGE = 14.0;
    private static final long VOLTAGE_POLL_NS = 50_000_000L;

    private enum State { IDLE, MEASURING, DONE, STOPPED }

    // Hardware & core
    private DcMotorEx motor1;
    private DcMotorEx motor2;
    private DcMotorEx encoderMotor;
    private DcMotorSimple feeder;
    private Servo gate;
    private Servo hood;
    private VoltageSensor voltageSensor;
    private FsaShooterCore core;

    private double lastWritten1 = Double.NaN;
    private double lastWritten2 = Double.NaN;
    private double lastFeederPower = Double.NaN;
    private double lastGatePos = Double.NaN;
    private boolean gateCommanded = false;
    private double batteryV = NOMINAL_VOLTAGE;
    private long lastVoltNs = 0L;
    private long lastLoopNs = 0L;

    // Config & state
    private FsaShooterCore.Config savedCfg;
    private boolean jsonValid;
    private State state = State.IDLE;
    private boolean prevA, prevB, prevX, prevY;

    // Live dip tracker (rolling pre-dip baseline + back-traced dip start + raw peak drop)
    private boolean inDip, baselineInit, feederLatchedCut, feedPulseActive;
    private double baselineRpm, dipBaseline, dipStartT, dipMinRaw, dipMinFilt, dipMinT, settledSec;
    private final List<double[]> preHist = new ArrayList<>(); // {t, filtRpm, rawRpm}
    private final List<Double> drops = new ArrayList<>();
    private final List<Double> durs = new ArrayList<>();
    private double medDrop, medDur = 0.080;
    private String saveStatus = "";

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        motor1 = hardwareMap.get(DcMotorEx.class, MOTOR_1_NAME);
        motor2 = (MOTOR_2_NAME != null && !MOTOR_2_NAME.trim().isEmpty())
                ? hardwareMap.get(DcMotorEx.class, MOTOR_2_NAME.trim()) : null;
        encoderMotor = (ENCODER_PORT_NAME != null && !ENCODER_PORT_NAME.trim().isEmpty())
                ? hardwareMap.get(DcMotorEx.class, ENCODER_PORT_NAME.trim()) : motor1;
        voltageSensor = selectVoltageSensor();

        configureShooterMotor(motor1, MOTOR_1_REVERSE);
        if (motor2 != null) {
            configureShooterMotor(motor2, MOTOR_2_REVERSE);
        }

        if (FEEDER_NAME != null && !FEEDER_NAME.trim().isEmpty()) {
            feeder = hardwareMap.get(DcMotorSimple.class, FEEDER_NAME.trim());
            if (feeder instanceof DcMotor) {
                DcMotor m = (DcMotor) feeder;
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
            feeder.setDirection(FEEDER_REVERSE ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        if (GATE_SERVO_NAME != null && !GATE_SERVO_NAME.trim().isEmpty()) {
            gate = hardwareMap.get(Servo.class, GATE_SERVO_NAME.trim());
        }
        if (HOOD_SERVO_NAME != null && !HOOD_SERVO_NAME.trim().isEmpty()) {
            hood = hardwareMap.get(Servo.class, HOOD_SERVO_NAME.trim());
        }

        // Never move servos during init() (competition rule safe)
        pollVoltage(System.nanoTime());
        reloadJson();
        core = new FsaShooterCore(copyForMeasurement(savedCfg));

        telemetry.setMsTransmissionInterval(100);
        showTelemetry();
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

    private static void configureShooterMotor(DcMotorEx motor, boolean reversed) {
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
    }

    @Override
    public void loop() {
        long nowNs = System.nanoTime();
        double t = nowNs * 1e-9;
        double dt = lastLoopNs == 0L ? 0.0 : Math.min(0.10, Math.max(0.0, (nowNs - lastLoopNs) * 1e-9));
        lastLoopNs = nowNs;

        boolean aEdge = gamepad1.a && !prevA; prevA = gamepad1.a;
        boolean bEdge = gamepad1.b && !prevB; prevB = gamepad1.b;
        boolean xEdge = gamepad1.x && !prevX; prevX = gamepad1.x;
        boolean yEdge = gamepad1.y && !prevY; prevY = gamepad1.y;

        if ((bEdge || yEdge) && state == State.MEASURING) {
            stopAll();
            state = State.STOPPED;
        }

        updateShooter(nowNs, t, dt);

        switch (state) {
            case IDLE:
            case DONE:
            case STOPPED:
                if (aEdge) startMeasuring();
                break;
            case MEASURING:
                trackShot(t, dt);
                updateFeedControl();
                if ((xEdge && !drops.isEmpty()) || drops.size() >= TARGET_SHOTS) {
                    finishAndSave();
                }
                break;
        }
        showTelemetry();
    }

    @Override
    public void stop() {
        stopAll();
    }

    // ==================== Hardware / Core Bridge ====================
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

    private void updateShooter(long nowNs, double nowSec, double dt) {
        pollVoltage(nowNs);
        int encPos = encoderMotor != null ? encoderMotor.getCurrentPosition() : 0;
        double hubVel = encoderMotor != null ? encoderMotor.getVelocity() : 0.0;
        double out = core.update(encPos, hubVel, batteryV, false, dt, nowSec);
        writeShooterPowers(out, false);
    }

    private void writeShooterPowers(double p, boolean force) {
        if (motor1 != null && (force || Double.isNaN(lastWritten1) || Math.abs(p - lastWritten1) > 1e-3)) {
            motor1.setPower(p);
            lastWritten1 = p;
        }
        if (motor2 != null && (force || Double.isNaN(lastWritten2) || Math.abs(p - lastWritten2) > 1e-3)) {
            motor2.setPower(p);
            lastWritten2 = p;
        }
    }

    private void writeFeeder(double p, boolean force) {
        if (feeder == null) return;
        if (force || Double.isNaN(lastFeederPower) || Math.abs(p - lastFeederPower) > 1e-3) {
            feeder.setPower(p);
            lastFeederPower = p;
        }
    }

    private void writeGate(boolean open, boolean force) {
        if (gate == null) return;
        double pos = Range.clip(open ? GATE_OPEN_POS : GATE_CLOSED_POS, 0.0, 1.0);
        if (force || !gateCommanded || Double.isNaN(lastGatePos) || Math.abs(pos - lastGatePos) > 1e-4) {
            gate.setPosition(pos);
            lastGatePos = pos;
            gateCommanded = true;
        }
    }

    private void stopFeedMechanisms(boolean force) {
        feedPulseActive = false;
        writeFeeder(0.0, force);
        if (gate != null && (gateCommanded || state == State.MEASURING)) {
            writeGate(false, force);
        }
    }

    private void stopAll() {
        stopFeedMechanisms(true);
        if (core != null) core.stop();
        writeShooterPowers(0.0, true);
    }

    // ==================== Measurement Logic ====================
    private void reloadJson() {
        savedCfg = FsaShooterCore.loadFromFile(JSON_PATH);
        jsonValid = savedCfg != null && savedCfg.isLoadedFromJson();
        if (savedCfg == null) {
            savedCfg = new FsaShooterCore.Config();
        }
    }

    private void startMeasuring() {
        reloadJson();
        core.setConfig(copyForMeasurement(savedCfg));
        core.resetController();
        core.setTargetRpm(TARGET_RPM);
        drops.clear(); durs.clear(); preHist.clear();
        inDip = false; baselineInit = false; feederLatchedCut = false; feedPulseActive = false;
        baselineRpm = TARGET_RPM; settledSec = 0.0;
        if (hood != null) hood.setPosition(Range.clip(SAFE_HOOD_POS, 0.0, 1.0));
        writeFeeder(0.0, true);
        if (gate != null) writeGate(false, true);
        state = State.MEASURING;
    }

    private void updateFeedControl() {
        if (!gamepad1.right_bumper) {
            feederLatchedCut = false;
            feedPulseActive = false;
            writeGate(false, false);
            writeFeeder(0.0, false);
            return;
        }
        if (inDip || feederLatchedCut) {
            feedPulseActive = false;
            writeGate(false, false);
            writeFeeder(0.0, false);
            return;
        }
        if (!feedPulseActive && settledSec >= 0.25) {
            feedPulseActive = true;
        }
        if (feedPulseActive) {
            writeGate(true, false);
            writeFeeder(FEEDER_POWER, false);
        } else {
            writeGate(false, false);
            writeFeeder(0.0, false);
        }
    }

    private void trackShot(double t, double dt) {
        double rpm = core.rpm();
        double raw = core.rawRpm();
        double noiseFilt = Math.max(3.0, 0.55 * Math.max(3.0, savedCfg.noiseStdRpm));
        double dropThresh = Math.max(20.0, 2.8 * noiseFilt);
        double bandTol = Math.max(25.0, Math.max(savedCfg.readyToleranceRpm, 2.5 * noiseFilt));

        if (!inDip) {
            boolean wasSettled = settledSec >= 0.25;
            if (Math.abs(TARGET_RPM - rpm) <= bandTol) {
                settledSec = Math.min(2.0, settledSec + dt);
                if (!baselineInit) {
                    baselineRpm = rpm;
                    baselineInit = true;
                } else {
                    baselineRpm += (1.0 - Math.exp(-dt / 0.20)) * (rpm - baselineRpm);
                }
            } else {
                settledSec = 0.0;
            }

            preHist.add(new double[]{t, rpm, raw});
            while (preHist.size() > 2 && t - preHist.get(0)[0] > 0.40) {
                preHist.remove(0);
            }

            double dropNow = baselineRpm - rpm;
            if (wasSettled && dropNow >= dropThresh) {
                inDip = true;
                feederLatchedCut = true;
                feedPulseActive = false;
                writeGate(false, false);
                writeFeeder(0.0, false);
                dipBaseline = baselineRpm;
                dipMinRaw = Math.min(raw, rpm);
                dipMinFilt = rpm;
                dipMinT = t;
                settledSec = 0.0;

                // Back-trace dipStartT to baseline exit
                dipStartT = t;
                double exitMargin = Math.max(8.0, 0.30 * dropThresh);
                for (int i = preHist.size() - 1; i >= 0; i--) {
                    double[] h = preHist.get(i);
                    if (t - h[0] > 0.20) break;
                    dipStartT = h[0];
                    if (dipBaseline - h[1] <= exitMargin) break;
                }
            }
        } else {
            if (raw < dipMinRaw) dipMinRaw = raw;
            if (rpm < dipMinFilt) { dipMinFilt = rpm; dipMinT = t; }
            if ((dipBaseline - rpm) < 0.40 * dropThresh || (t - dipStartT) >= 0.35) {
                double drop = dipBaseline - dipMinRaw;
                double dur = Range.clip(dipMinT - dipStartT, 0.045, 0.160);
                if (drop >= dropThresh) {
                    drops.add(drop);
                    durs.add(dur);
                }
                inDip = false;
                preHist.clear();
            }
        }
    }

    private void finishAndSave() {
        stopAll();
        medDrop = median(drops);
        medDur = Range.clip(median(durs), 0.045, 0.160);

        FsaShooterCore.Config latest = FsaShooterCore.loadFromFile(JSON_PATH);
        jsonValid = latest != null && latest.isLoadedFromJson();
        if (!jsonValid) {
            saveStatus = "BLOCKED: missing Stage-1 JSON -> run ShooterTunar first!";
        } else {
            // Update ONLY ball-impact fields -- preserves ALL Stage-1 gains
            savedCfg = latest;
            savedCfg.expectedBallDropRpm = medDrop;
            savedCfg.ballDropCalibRpm = TARGET_RPM;
            savedCfg.ballDurationSec = medDur;
            boolean ok = FsaShooterCore.saveToFile(JSON_PATH, savedCfg);
            saveStatus = (ok ? "UPDATED -> " : "SAVE FAIL -> ") + JSON_PATH;
        }
        state = State.DONE;
    }

    // ==================== Driver Station Telemetry ====================
    private void showTelemetry() {
        if (state == State.DONE) {
            telemetry.addData("Status", String.format(Locale.US, "DONE | %d shots measured", drops.size()));
            telemetry.addData("Ball", String.format(Locale.US, "drop %.0f rpm @ %.0f | dur %.0f ms",
                    medDrop, TARGET_RPM, medDur * 1000.0));
            telemetry.addData("JSON", saveStatus);
            telemetry.addData("Profile", String.format(Locale.US,
                    "shooter.setBallProfile(%.1f, %.3f, %.0f);", medDrop, medDur, TARGET_RPM));
            telemetry.addData("Action", "Press A to re-measure");
            telemetry.update();
            return;
        }
        String jsonNote = jsonValid
                ? savedCfg.loadStatus()
                : "NO STAGE-1 JSON - run ShooterTunar first (save blocked)";
        telemetry.addData("Status", state.name() + " (" + jsonNote + ")");
        telemetry.addData("Live", String.format(Locale.US, "RPM %.0f/%.0f  pwr %.2f  V %.1f  %s",
                core.rpm(), core.targetRpm(), core.power(), core.batteryVoltage(),
                settledSec >= 0.25 ? "SETTLED" : "SETTLING"));
        if (state == State.MEASURING) {
            telemetry.addData("Shots", String.format(Locale.US, "%d/%d%s", drops.size(), TARGET_SHOTS,
                    drops.isEmpty() ? "" : String.format(Locale.US, " (last -%.0f rpm)", drops.get(drops.size() - 1))));
            String feedHint = (feeder != null || gate != null)
                    ? "Hold RB per ball | "
                    : "Hand-feed balls | ";
            telemetry.addData("Action", drops.isEmpty()
                    ? feedHint + "B/Y: E-stop"
                    : feedHint + "X: save early | B/Y: E-stop");
        } else {
            telemetry.addData("FeedHW", String.format(Locale.US, "feeder=%s gate=%s",
                    feeder != null ? "OK" : "NONE(hand-feed)", gate != null ? "OK" : "NONE"));
            telemetry.addData("Action", "Press A to spin up to " + (int) TARGET_RPM + " RPM");
        }
        telemetry.update();
    }

    private static FsaShooterCore.Config copyForMeasurement(FsaShooterCore.Config s) {
        FsaShooterCore.Config c = (s != null) ? s.copy() : new FsaShooterCore.Config();
        c.maxRpm = Math.max(c.maxRpm, TARGET_RPM + 500.0);
        c.nominalVoltage = NOMINAL_VOLTAGE;
        c.minCompVoltage = MIN_VOLTAGE;
        c.maxCompVoltage = MAX_VOLTAGE;
        c.ffVoltageComp = true;
        c.fullVoltageComp = false;
        c.allowNegativePower = false;
        c.ticksPerRev = TICKS_PER_REV;
        c.wheelPerEncoder = GEAR_RATIO;
        c.encoderReversed = ENCODER_REVERSE;
        c.ballDetectionEnabled = false; // measure raw dip cleanly
        c.faultAutoRepairEnabled = false;
        return c;
    }

    private static double median(List<Double> v) {
        List<Double> c = new ArrayList<>(v);
        Collections.sort(c);
        int n = c.size();
        return n % 2 == 1 ? c.get(n / 2) : 0.5 * (c.get(n / 2 - 1) + c.get(n / 2));
    }
}
