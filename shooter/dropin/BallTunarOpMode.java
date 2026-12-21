package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import java.io.File;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Optional Fine-Tuning & Real-Ball Verification OpMode ("Ball Tunar"):
 * Measures THIS robot's exact ball-impact RPM drop and contact duration from 3-5 live shots,
 * then updates expectedBallDropRpm, ballDropCalibRpm, and ballDurationSec in shooter_tunar.json
 * (preserving all existing gains from ShooterTunarOpMode).
 *
 * NOTE: Completely optional! FsaShooter already works out of the box using causal
 * DelayAligned_DuBall + physics inertia auto-drop (0.024 * plantAccel).
 * Run ShooterTunarOpMode FIRST — saving is blocked if shooter_tunar.json does not exist.
 */
@TeleOp(name = "Ball Tunar", group = "Tunar")
public class BallTunarOpMode extends OpMode {
    // ==================== EDIT ONLY THESE LINES ====================
    private static final String  MOTOR_1_NAME      = "shooter1";
    private static final boolean MOTOR_1_REVERSE   = false;
    private static final String  MOTOR_2_NAME      = "shooter2"; // "" for 1-motor shooter
    private static final boolean MOTOR_2_REVERSE   = true;
    private static final String  ENCODER_PORT_NAME = "";         // "" = use MOTOR_1_NAME
    private static final boolean ENCODER_REVERSE   = false;
    private static final double  TICKS_PER_REV     = 28.0;
    private static final double  GEAR_RATIO        = 1.0;        // flywheel revolutions per encoder revolution
    private static final String  FEEDER_NAME       = "";         // "" = hand-feed; or DcMotor/CRServo name
    private static final boolean FEEDER_REVERSE    = false;
    private static final double  FEEDER_POWER      = 0.80;
    private static final double  TARGET_RPM        = 1200.0;
    private static final String  JSON_PATH         = FsaShooter.DEFAULT_JSON_PATH;
    // ===============================================================

    private static final int TARGET_SHOTS = 5;

    private enum State { IDLE, MEASURING, DONE, STOPPED }

    private FsaShooter shooter;
    private DcMotorSimple feeder;
    private double lastFeederPower = Double.NaN;
    private FsaShooter.Config savedCfg;
    private boolean jsonExists;
    private State state = State.IDLE;
    private boolean prevA, prevX, prevY;
    private double prevT = Double.NaN;

    // Live dip tracker (rolling pre-dip baseline + back-traced dip start + raw peak drop)
    private boolean inDip, baselineInit, feederLatchedCut;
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

        DcMotorEx m1 = hardwareMap.get(DcMotorEx.class, MOTOR_1_NAME);
        DcMotorEx m2 = (MOTOR_2_NAME != null && !MOTOR_2_NAME.trim().isEmpty())
                ? hardwareMap.get(DcMotorEx.class, MOTOR_2_NAME.trim()) : null;
        DcMotorEx enc = (ENCODER_PORT_NAME != null && !ENCODER_PORT_NAME.trim().isEmpty())
                ? hardwareMap.get(DcMotorEx.class, ENCODER_PORT_NAME.trim()) : m1;
        if (FEEDER_NAME != null && !FEEDER_NAME.trim().isEmpty()) {
            feeder = hardwareMap.get(DcMotorSimple.class, FEEDER_NAME.trim());
            feeder.setDirection(FEEDER_REVERSE ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        VoltageSensor vs = FsaShooter.selectVoltageSensor(hardwareMap);

        reloadJson();
        shooter = new FsaShooter(m1, m2, enc, TICKS_PER_REV, vs)
                .setVoltageSensors(hardwareMap.voltageSensor)
                .setDirections(MOTOR_1_REVERSE, MOTOR_2_REVERSE)
                .setGearRatio(GEAR_RATIO)
                .setEncoderReversed(ENCODER_REVERSE)
                .setConfig(copyForMeasurement(savedCfg));
        telemetry.setMsTransmissionInterval(100);
        showTelemetry();
    }

    @Override
    public void loop() {
        double t = getRuntime();
        double dt = Double.isNaN(prevT) ? 0.020 : Math.min(0.10, Math.max(0.0, t - prevT));
        prevT = t;

        boolean aEdge = gamepad1.a && !prevA; prevA = gamepad1.a;
        boolean xEdge = gamepad1.x && !prevX; prevX = gamepad1.x;
        boolean yEdge = gamepad1.y && !prevY; prevY = gamepad1.y;

        if (yEdge && state == State.MEASURING) {
            stopAll();
            state = State.STOPPED;
        }

        shooter.update(false);

        switch (state) {
            case IDLE:
            case DONE:
            case STOPPED:
                if (aEdge) startMeasuring();
                break;
            case MEASURING:
                trackShot(t, dt);
                if (feeder != null) {
                    if (!gamepad1.right_bumper) feederLatchedCut = false;
                    double wantP = (gamepad1.right_bumper && !inDip && !feederLatchedCut) ? FEEDER_POWER : 0.0;
                    writeFeeder(wantP, false);
                }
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

    private void reloadJson() {
        File f = new File(JSON_PATH);
        jsonExists = f.exists() && f.isFile();
        savedCfg = FsaShooter.Config.fromJson(f);
    }

    private void startMeasuring() {
        reloadJson();
        shooter.setConfig(copyForMeasurement(savedCfg));
        shooter.resetController();
        shooter.setTargetRpm(TARGET_RPM);
        drops.clear(); durs.clear(); preHist.clear();
        inDip = false; baselineInit = false; feederLatchedCut = false;
        baselineRpm = TARGET_RPM; settledSec = 0.0;
        writeFeeder(0.0, true);
        state = State.MEASURING;
    }

    private void trackShot(double t, double dt) {
        double rpm = shooter.rpm();
        double raw = shooter.rawRpm();
        double noiseFilt = Math.max(3.0, 0.55 * Math.max(3.0, savedCfg.noiseStdRpm));
        double dropThresh = Math.max(20.0, 2.8 * noiseFilt);
        double bandTol = Math.max(25.0, Math.max(savedCfg.readyToleranceRpm, 2.5 * noiseFilt));

        if (!inDip) {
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
            if (settledSec >= 0.25 && dropNow >= dropThresh) {
                inDip = true;
                feederLatchedCut = true;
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

        File f = new File(JSON_PATH);
        jsonExists = f.exists() && f.isFile();
        if (!jsonExists) {
            saveStatus = "BLOCKED: missing JSON -> run Shooter Tunar first!";
        } else {
            // Update ONLY ball profile in savedCfg — preserves ALL existing gains from ShooterTunar!
            savedCfg.expectedBallDropRpm = medDrop;
            savedCfg.ballDropCalibRpm = TARGET_RPM;
            savedCfg.ballDurationSec = medDur;
            boolean ok = savedCfg.saveJson(JSON_PATH);
            saveStatus = (ok ? "UPDATED -> " : "SAVE FAIL -> ") + JSON_PATH;
        }
        state = State.DONE;
    }

    private void writeFeeder(double p, boolean force) {
        if (feeder == null) return;
        if (force || Double.isNaN(lastFeederPower) || Math.abs(p - lastFeederPower) > 1e-3) {
            feeder.setPower(p);
            lastFeederPower = p;
        }
    }

    private void stopAll() {
        writeFeeder(0.0, true);
        if (shooter != null) shooter.stop();
    }

    // ==================== Ultra-Clean 5-Line Driver Station Telemetry ====================
    private void showTelemetry() {
        if (state == State.DONE) {
            telemetry.addData("Status", String.format(Locale.US, "DONE | %d shots measured", drops.size()));
            telemetry.addData("Ball", String.format(Locale.US, "drop %.0f rpm @ %.0f | dur %.0f ms",
                    medDrop, TARGET_RPM, medDur * 1000.0));
            telemetry.addData("JSON", saveStatus);
            telemetry.addData("Copy", String.format(Locale.US, "shooter.setBallProfile(%.1f, %.3f, %.0f);",
                    medDrop, medDur, TARGET_RPM));
            telemetry.addData("Action", "Press A to re-measure");
            telemetry.update();
            return;
        }
        String jsonNote = jsonExists ? savedCfg.loadStatus() : "NO JSON - run Shooter Tunar first (save blocked)";
        telemetry.addData("Status", state.name() + " (" + jsonNote + ")");
        telemetry.addData("Live", String.format(Locale.US, "RPM %.0f/%.0f  pwr %.2f  V %.1f",
                shooter.rpm(), shooter.targetRpm(), shooter.power(), shooter.batteryVoltage()));
        if (state == State.MEASURING) {
            telemetry.addData("Shots", String.format(Locale.US, "%d/%d%s", drops.size(), TARGET_SHOTS,
                    drops.isEmpty() ? "" : String.format(Locale.US, " (last -%.0f rpm)", drops.get(drops.size() - 1))));
            String feedHint = feeder != null ? "Hold RB per ball | " : "Hand-feed balls | ";
            telemetry.addData("Action", drops.isEmpty()
                    ? feedHint + "Y: stop"
                    : feedHint + "X: save now | Y: stop");
        } else {
            telemetry.addData("Action", "Optional fine-tune: press A to spin up to " + (int) TARGET_RPM + " RPM");
        }
        telemetry.update();
    }

    private static FsaShooter.Config copyForMeasurement(FsaShooter.Config s) {
        FsaShooter.Config c = new FsaShooter.Config();
        c.kS = s.kS; c.kV = s.kV; c.kP = s.kP; c.kI = s.kI; c.kQ = s.kQ;
        c.iZoneRpm = s.iZoneRpm; c.deadTimeSec = s.deadTimeSec; c.plantAccel = s.plantAccel;
        c.coastTauSec = s.coastTauSec; c.rpmFilterTauSec = s.rpmFilterTauSec;
        c.readyToleranceRpm = s.readyToleranceRpm; c.readySettleSec = s.readySettleSec;
        c.maxRpm = s.maxRpm; c.noiseStdRpm = s.noiseStdRpm;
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
