package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Optional 2nd Tunar: measures THIS robot's exact ball-impact RPM drop and contact duration
 * from 3-5 live shots, then updates shooter_tunar.json in place (preserving all existing gains!).
 *
 * Skip this OpMode if you want — FsaShooter works out of the box using the auto 0.08 * targetRpm rule.
 * Supports optional feeder motor OR CRServo (DcMotorSimple), or hand-feeding when FEEDER_MOTOR_NAME = "".
 */
@TeleOp(name = "Ball Tunar", group = "Tunar")
public class BallTunarOpMode extends OpMode {
    // ==================== EDIT ONLY THESE LINES ====================
    private static final String  MOTOR_1_NAME      = "shooter1";
    private static final String  MOTOR_2_NAME      = "shooter2"; // "" for 1-motor shooter
    private static final boolean MOTOR_1_REVERSE   = false;
    private static final boolean MOTOR_2_REVERSE   = true;
    private static final double  TICKS_PER_REV     = 28.0;
    private static final String  FEEDER_MOTOR_NAME = "";         // "" = hand-feed; or DcMotor/CRServo name
    private static final double  FEEDER_POWER      = 0.80;
    private static final double  TARGET_RPM        = 1200.0;
    private static final String  JSON_PATH         = FsaShooter.DEFAULT_JSON_PATH;
    // ===============================================================

    private static final int TARGET_SHOTS = 5;

    private enum State { IDLE, MEASURING, DONE, STOPPED }

    private FsaShooter shooter;
    private DcMotorSimple feeder;
    private FsaShooter.Config savedCfg;
    private State state = State.IDLE;
    private boolean prevA, prevX, prevY;
    private double prevT = Double.NaN;

    // Live dip tracker
    private boolean inDip;
    private double dipStartT, dipMinRpm, dipMinT, settledSec;
    private final List<Double> drops = new ArrayList<>();
    private final List<Double> durs = new ArrayList<>();
    private double medDrop, medDur = 0.080;
    private String saveStatus = "";

    @Override
    public void init() {
        DcMotorEx m1 = hardwareMap.get(DcMotorEx.class, MOTOR_1_NAME);
        DcMotorEx m2 = (MOTOR_2_NAME != null && !MOTOR_2_NAME.trim().isEmpty())
                ? hardwareMap.get(DcMotorEx.class, MOTOR_2_NAME.trim()) : null;
        if (FEEDER_MOTOR_NAME != null && !FEEDER_MOTOR_NAME.trim().isEmpty()) {
            feeder = hardwareMap.get(DcMotorSimple.class, FEEDER_MOTOR_NAME.trim());
        }
        VoltageSensor vs = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next() : null;

        savedCfg = FsaShooter.Config.fromJson(JSON_PATH);
        shooter = new FsaShooter(m1, m2, TICKS_PER_REV, vs)
                .setDirections(MOTOR_1_REVERSE, MOTOR_2_REVERSE)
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
                if (feeder != null) feeder.setPower(gamepad1.right_bumper ? FEEDER_POWER : 0.0);
                trackShot(t, dt);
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

    private void startMeasuring() {
        savedCfg = FsaShooter.Config.fromJson(JSON_PATH);
        shooter.setConfig(copyForMeasurement(savedCfg));
        shooter.resetController();
        shooter.setTargetRpm(TARGET_RPM);
        drops.clear(); durs.clear();
        inDip = false; settledSec = 0.0;
        state = State.MEASURING;
    }

    private void trackShot(double t, double dt) {
        double rpm = shooter.rpm();
        double noise = Math.max(4.0, savedCfg.noiseStdRpm);
        double dropThresh = Math.max(35.0, 3.5 * noise);
        double err = TARGET_RPM - rpm;

        if (!inDip) {
            if (Math.abs(err) <= Math.max(25.0, 2.0 * noise)) settledSec = Math.min(2.0, settledSec + dt);
            if (settledSec >= 0.25 && err >= dropThresh) {
                inDip = true; dipStartT = t; dipMinRpm = rpm; dipMinT = t; settledSec = 0.0;
            }
        } else {
            if (rpm < dipMinRpm) { dipMinRpm = rpm; dipMinT = t; }
            if (err < 0.45 * dropThresh || t - dipStartT >= 0.35) {
                double drop = TARGET_RPM - dipMinRpm;
                double dur = Range.clip((dipMinT - dipStartT) + 0.025, 0.045, 0.160);
                if (drop >= dropThresh) {
                    drops.add(drop);
                    durs.add(dur);
                }
                inDip = false;
            }
        }
    }

    private void finishAndSave() {
        stopAll();
        medDrop = median(drops);
        medDur = Range.clip(median(durs), 0.045, 0.160);
        // Update ONLY ball profile in savedCfg — preserves ALL existing gains from ShooterTunar!
        savedCfg.expectedBallDropRpm = medDrop;
        savedCfg.ballDurationSec = medDur;
        boolean ok = savedCfg.saveJson(JSON_PATH);
        saveStatus = (ok ? "UPDATED -> " : "SAVE FAIL -> ") + JSON_PATH;
        state = State.DONE;
    }

    private void stopAll() {
        if (feeder != null) feeder.setPower(0.0);
        if (shooter != null) shooter.stop();
    }

    // ==================== Ultra-Clean 5-Line Driver Station Telemetry ====================
    private void showTelemetry() {
        if (state == State.DONE) {
            telemetry.addData("Status", String.format(Locale.US, "DONE | %d shots measured", drops.size()));
            telemetry.addData("Ball", String.format(Locale.US, "drop %.0f rpm | dur %.0f ms", medDrop, medDur * 1000.0));
            telemetry.addData("JSON", saveStatus);
            telemetry.addData("Copy", String.format(Locale.US, "shooter.setBallProfile(%.1f, %.3f);", medDrop, medDur));
            telemetry.addData("Action", "Press A to re-measure");
            telemetry.update();
            return;
        }
        telemetry.addData("Status", state.name() + " (" + savedCfg.loadStatus() + ")");
        telemetry.addData("Live", String.format(Locale.US, "RPM %.0f/%.0f  pwr %.2f  V %.1f",
                shooter.rpm(), shooter.targetRpm(), shooter.power(), shooter.batteryVoltage()));
        if (state == State.MEASURING) {
            telemetry.addData("Shots", String.format(Locale.US, "%d/%d%s", drops.size(), TARGET_SHOTS,
                    drops.isEmpty() ? "" : String.format(Locale.US, " (last -%.0f rpm)", drops.get(drops.size() - 1))));
            String feedHint = feeder != null ? "Hold RB to feed | " : "Hand-feed balls | ";
            telemetry.addData("Action", drops.isEmpty()
                    ? feedHint + "Y: stop"
                    : feedHint + "X: save now | Y: stop");
        } else {
            telemetry.addData("Action", "Press A to spin up to " + (int) TARGET_RPM + " RPM");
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
