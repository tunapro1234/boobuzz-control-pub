package org.firstinspires.ftc.teamcode.opmodes.test;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.Live;
import org.firstinspires.ftc.teamcode.config.Settings;
import org.firstinspires.ftc.teamcode.config.ShotLog;
import org.firstinspires.ftc.teamcode.robot.Hubs;
import org.firstinspires.ftc.teamcode.robot.Tele;
import org.firstinspires.ftc.teamcode.subsystems.Funnel;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.tuning.ShooterTunarCore;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.io.Writer;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * TEST 3 - Shooter tunar (Tuna, 12 Dec): measures the shooter and tunes FF + PI automatically. NO BALLS.
 * Fully automatic on START (no joystick required, about 80 s). Funnel and intake stay off, gate stays closed, hood is not commanded.
 *
 * Stages (engine and math: tuning/ShooterTunarCore, desk test tools/shooter_tune/tunar/run.sh):
 *   FF open-loop power steps -> kS, kV (auto-saved); plant step 900 <-> 1150 rpm -> K, tau, dead time;
 *   FF-only hold at 1000 and top -> noise, DFT peak, one-encoder-rev speed; relay -> Ku, Pu;
 *   gains (STABLE / FAST lambda, Tyreus-Luyben); validation on 1000 -> top steps -> auto-saves best safe gains.
 *
 * Gains under test are put into the Shooter statics only around shooter.update() and restored right after it.
 * Auto-save writes Shooter.kS/kV after FF and Shooter.kS/kV/kP/kI on DONE via Settings.set + Settings.save.
 * Files: /sdcard/FIRST/zaganos/shooter_tune/<time>-tunar.csv (every loop) and <time>-summary.txt.
 */
@TeleOp(name = "TEST 3 - Shooter tunar", group = "1 test")
public class ShooterTunar extends OpMode {
    /** Never above this, even if Shooter.maxRpm is higher (1250 = robot setting on 12 Dec). */
    private static final double TOP_RPM = 1250.0;
    private static final File DIR = new File("/sdcard/FIRST/zaganos/shooter_tune");

    private Telemetry t;
    private Hubs hubs;
    private Shooter shooter;
    private Funnel funnel;
    private Gate gate;
    private Intake intake;
    private ShooterTunarCore core;
    private ShooterTunarCore.Cmd cmd;
    private double[] saved; // kS, kV, kP, kI just before this loop's shooter.update()
    private ShooterTunarCore.Stage lastStage;
    private long startNs;
    private double lastT = Double.NaN;
    private Files files;
    private boolean summaryWritten, ffSaved, finalSaved;
    private String saveLine = "";

    @Override
    public void init() {
        t = Tele.joined(telemetry);
        hubs = new Hubs(hardwareMap);
        shooter = new Shooter(hardwareMap);
        funnel = new Funnel(hardwareMap);
        gate = new Gate(hardwareMap);
        intake = new Intake(hardwareMap);
        ShotLog.reset();
        startNs = System.nanoTime();
        t.addLine("TEST 3 - Shooter tunar. NO BALLS. AUTO on START (no joystick needed, auto-saves FF + PI).");
        t.addLine("STOP or B = instant abort.");
        t.update();
    }

    @Override
    public void init_loop() {
        hubs.update();
        t.addLine("TEST 3 - Shooter tunar. NO BALLS, hands away.");
        t.addLine("AUTO on START: MOTOR -> FF -> PLANT -> NOISE -> RELAY -> VALIDATE and auto-saves (no joystick needed).");
        t.addData("Battery", "%.2f V", hubs.voltage());
        t.addLine("Press START to begin. STOP or B = instant abort.");
        t.update();
    }

    @Override
    public void start() {
        startSequence();
    }

    private double top() {
        return Math.min(Shooter.maxRpm, TOP_RPM);
    }

    private ShooterTunarCore.Gains currentGains() {
        return new ShooterTunarCore.Gains("CURRENT", Shooter.kS, Shooter.kV, Shooter.kP, Shooter.kI, Shooter.kD,
                Shooter.deadTimeSec, Shooter.plantAccel, Shooter.rpmFilterTauSec, Shooter.iZoneRpm,
                Shooter.kQ, Shooter.bangBandRpm, false);
    }

    private void startSequence() {
        core = new ShooterTunarCore(top(), Shooter.ticksPerRev, Shooter.wheelPerMotor, Shooter.encoderReversed, currentGains());
        String stamp = new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new Date());
        if (files != null) files.close();
        files = new Files(stamp);
        files.append("t,stage,cmd,u,target,kP,kI,kD,kQ,bang_rpm,dead_s,b0,tau_f,power,V,rpm_raw,rpm_filt,rpm_pred,rpm_rev1,rpm_rev4,ticks\n");
        summaryWritten = false;
        ffSaved = false;
        finalSaved = false;
        saveLine = "";
        lastStage = null;
        core.start(now());
    }

    private double now() {
        return (System.nanoTime() - startNs) * 1e-9;
    }

    @Override
    public void loop() {
        hubs.update();
        double v = hubs.rawVoltage() > 1.0 ? hubs.rawVoltage() : hubs.voltage();
        // Remote (settings app / laptop): POST /api/cmd {"opMode":"TEST 3 - Shooter tunar","cmd":"start"|"abort"}
        boolean remoteStart = false, remoteAbort = false;
        org.json.JSONObject c;
        while ((c = org.firstinspires.ftc.teamcode.config.Commands.poll()) != null) {
            String k = c.optString("cmd", "");
            if (k.equals("start")) remoteStart = true;
            else if (k.equals("abort")) remoteAbort = true;
        }
        if (gamepad1.bWasPressed() || remoteAbort) {
            if (core != null && core.running()) {
                core.abort(remoteAbort ? "remote abort" : "B pressed");
                writeSummary();
            }
        } else if (gamepad1.aWasPressed()) {
            if (core != null && core.running()) {
                core.abort("A pressed");
                writeSummary();
            } else {
                startSequence();
            }
        } else if (remoteStart && (core == null || !core.running())) {
            startSequence();
        }
        cmd = core == null ? null : core.cmd();

        // apply the command, run the match shooter law once, put the statics back
        double tNow = now();
        ShooterTunarCore.Kind kind = cmd == null ? ShooterTunarCore.Kind.OFF : cmd.kind;
        saved = new double[]{Shooter.kS, Shooter.kV, Shooter.kP, Shooter.kI, Shooter.kD, Shooter.shotRecoveryKP,
                Shooter.deadTimeSec, Shooter.plantAccel, Shooter.rpmFilterTauSec, Shooter.iZoneRpm,
                Shooter.kQ, Shooter.bangBandRpm};
        try {
            if (cmd != null && cmd.reset) shooter.resetController();
            if (kind == ShooterTunarCore.Kind.OPEN) {
                Shooter.deadTimeSec = 0.0;
                Shooter.rpmFilterTauSec = cmd.gains != null ? cmd.gains.rpmFilterTauSec : 0.0;
                Shooter.kQ = 0.0;
                Shooter.bangBandRpm = 0.0;
                boolean compOn = Shooter.voltageComp || Shooter.ffVoltageComp;
                double vc = com.qualcomm.robotcore.util.Range.clip(v, Shooter.MIN_COMP_VOLTAGE, Shooter.MAX_COMP_VOLTAGE);
                double openScale = compOn && v > 1.0 ? Shooter.nominalVoltage / vc : 1.0;
                Shooter.MotorMask mask = cmd.motorMask == ShooterTunarCore.MASK_MOTOR1 ? Shooter.MotorMask.MOTOR1
                        : (cmd.motorMask == ShooterTunarCore.MASK_MOTOR2 ? Shooter.MotorMask.MOTOR2 : Shooter.MotorMask.BOTH);
                // Stage 0 single-motor check sends unscaled full power so a fresh (>12V) battery never reduces breakaway torque
                double scale = mask == Shooter.MotorMask.BOTH ? openScale : 1.0;
                shooter.setOpenLoopPower(cmd.u * scale, mask);
            } else if (kind == ShooterTunarCore.Kind.VELOCITY) {
                Shooter.kS = cmd.gains.kS;
                Shooter.kV = cmd.gains.kV;
                Shooter.kP = cmd.gains.kP;
                Shooter.kI = cmd.gains.kI;
                Shooter.kD = cmd.gains.kD;
                Shooter.kQ = cmd.gains.kQ;
                Shooter.bangBandRpm = cmd.gains.bangBandRpm;
                Shooter.deadTimeSec = cmd.gains.deadTimeSec;
                Shooter.plantAccel = cmd.gains.plantAccel;
                Shooter.rpmFilterTauSec = cmd.gains.rpmFilterTauSec;
                Shooter.iZoneRpm = cmd.gains.iZoneRpm;
                Shooter.shotRecoveryKP = 0.0;
                shooter.setTargetRpm(Math.min(cmd.target, top()));
            } else {
                shooter.stop();
            }
            shooter.update(v, false);
        } finally {
            restoreStatics();
            saved = null;
        }
        funnel.setPower(0.0);
        funnel.update();
        gate.update(false); // topsuz test: gate kapali kalir
        intake.set(0.0);
        intake.update();

        double loopMs = Double.isNaN(lastT) ? 0.0 : 1000.0 * (tNow - lastT);
        lastT = tNow;
        double rev = Double.NaN;
        if (core != null) {
            boolean wasRunning = core.running();
            core.step(tNow, shooter.rawRpm(), shooter.rpm(), shooter.ticks(), v, shooter.power());
            rev = core.revRpm();
            if (wasRunning && files != null) {
                files.append(String.format(Locale.US,
                        "%.4f,%s,%s,%.4f,%.0f,%.6f,%.6f,%.6f,%.6f,%.1f,%.4f,%.1f,%.4f,%.4f,%.3f,%.1f,%.1f,%.1f,%.1f,%.1f,%d\n",
                        tNow, core.stage(), kind, cmd.u, cmd.target,
                        cmd.gains == null ? 0.0 : cmd.gains.kP,
                        cmd.gains == null ? 0.0 : cmd.gains.kI,
                        cmd.gains == null ? 0.0 : cmd.gains.kD,
                        cmd.gains == null ? 0.0 : cmd.gains.kQ,
                        cmd.gains == null ? 0.0 : cmd.gains.bangBandRpm,
                        cmd.gains == null ? 0.0 : cmd.gains.deadTimeSec,
                        cmd.gains == null ? 0.0 : cmd.gains.plantAccel,
                        cmd.gains == null ? 0.0 : cmd.gains.rpmFilterTauSec,
                        shooter.power(), v, shooter.rawRpm(), shooter.rpm(), shooter.predictedRpm(), rev, core.rev4Rpm(), shooter.ticks()));
            }
            if (lastStage == ShooterTunarCore.Stage.MOTOR && core.stage() == ShooterTunarCore.Stage.FF) {
                saveLine = String.format(Locale.US, "MOTOR: PASS (m1 %.0f rpm, m2 %.0f rpm, ratio %.2f)",
                        core.motor1Peak(), core.motor2Peak(), core.motorRatio());
                RobotLog.ii("SHOOTERTUNAR", saveLine);
            }
            if (lastStage == ShooterTunarCore.Stage.FF && core.stage() == ShooterTunarCore.Stage.PLANT && !ffSaved) {
                autoSaveFF();
            }
            if (files != null && core.stage() != lastStage) files.flush(); // disk write at every stage end
            lastStage = core.stage();
            if (wasRunning && !core.running()) {
                if (core.stage() == ShooterTunarCore.Stage.DONE && !finalSaved) autoSaveFinal();
                writeSummary();
            }
        }
        ShotLog.record(shooter.targetRpm(), shooter.rpm(), shooter.power(), Shooter.readyToleranceRpm, false, false, false, false, false, 0,
                Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, v, loopMs, false, 0.0);

        String stage = core == null ? "IDLE" : core.stage().toString();
        Live.put("shooter.rpm", shooter.rpm());
        Live.put("shooter.target", shooter.targetRpm());
        Live.put("shooter.power", shooter.power());
        Live.put("battery", v);
        Live.status("Shooter tunar " + stage);

        t.addData("Stage", stage);
        t.addData("Status", core == null ? "IDLE" : core.status());
        t.addData("rpm / raw / 1-rev / 4-rev", "%.0f / %.0f / %.0f / %.0f", shooter.rpm(), shooter.rawRpm(), rev,
                core == null ? Double.NaN : core.rev4Rpm());
        t.addData("power / V", "%.3f / %.2f", shooter.power(), v);
        if (!saveLine.isEmpty()) t.addLine("[SAVE] " + saveLine);
        if (core != null) for (String line : core.resultLines()) t.addLine(line);
        if (files != null && files.error != null) t.addData("File error", files.error);
        if (summaryWritten) t.addLine("Summary: " + files.summaryName);
        t.addLine("Auto-saves FF + PI on completion. STOP or B = abort.");
        t.update();
    }

    private void autoSaveFF() {
        if (Double.isNaN(core.fitKS()) || Double.isNaN(core.fitKV())) return;
        try {
            Settings.set("Shooter.kS", core.fitKS());
            Settings.set("Shooter.kV", core.fitKV());
            Settings.save();
            ffSaved = true;
            saveLine = String.format(Locale.US, "FF SAVED: kS=%.4f kV=%.7f", core.fitKS(), core.fitKV());
            RobotLog.ii("SHOOTERTUNAR", saveLine);
        } catch (Exception ex) {
            saveLine = "FF SAVE ERROR: " + ex.getMessage();
        }
    }

    private void autoSaveFinal() {
        ShooterTunarCore.Gains pick = core.best();
        try {
            if (pick != null) {
                Settings.set("Shooter.kS", pick.kS);
                Settings.set("Shooter.kV", pick.kV);
                Settings.set("Shooter.kP", pick.kP);
                Settings.set("Shooter.kI", pick.kI);
                Settings.set("Shooter.kD", pick.kD);
                Settings.set("Shooter.kQ", pick.kQ);
                Settings.set("Shooter.bangBandRpm", pick.bangBandRpm);
                Settings.set("Shooter.deadTimeSec", pick.deadTimeSec);
                Settings.set("Shooter.plantAccel", pick.plantAccel);
                Settings.set("Shooter.rpmFilterTauSec", pick.rpmFilterTauSec);
                Settings.set("Shooter.iZoneRpm", pick.iZoneRpm);
                Settings.save();
                finalSaved = true;
                saveLine = String.format(Locale.US,
                        "SAVED BEST %s: kS=%.4f kV=%.7f kP=%.6f kI=%.6f kD=%.6f kQ=%.6f bang=%.0f L=%.3fs b0=%.0f tf=%.3fs iz=%.0f",
                        pick.name, pick.kS, pick.kV, pick.kP, pick.kI, pick.kD, pick.kQ, pick.bangBandRpm,
                        pick.deadTimeSec, pick.plantAccel, pick.rpmFilterTauSec, pick.iZoneRpm);
                RobotLog.ii("SHOOTERTUNAR", saveLine);
            } else if (!Double.isNaN(core.fitKS()) && !Double.isNaN(core.fitKV())) {
                if (!ffSaved) autoSaveFF();
                finalSaved = true;
                saveLine = String.format(Locale.US, "SAVED FF only (no safe PI): kS=%.4f kV=%.7f", core.fitKS(), core.fitKV());
                RobotLog.ii("SHOOTERTUNAR", saveLine);
            }
        } catch (Exception ex) {
            saveLine = "SAVE ERROR: " + ex.getMessage();
        }
    }

    private void restoreStatics() {
        if (saved == null) return; // nothing was changed yet
        Shooter.kS = saved[0];
        Shooter.kV = saved[1];
        Shooter.kP = saved[2];
        Shooter.kI = saved[3];
        Shooter.kD = saved[4];
        Shooter.shotRecoveryKP = saved[5];
        Shooter.deadTimeSec = saved[6];
        Shooter.plantAccel = saved[7];
        Shooter.rpmFilterTauSec = saved[8];
        Shooter.iZoneRpm = saved[9];
        Shooter.kQ = saved[10];
        Shooter.bangBandRpm = saved[11];
    }

    private void writeSummary() {
        if (files == null || core == null || summaryWritten) return;
        files.flush();
        String vcMode = Shooter.voltageComp ? "FULL (u = power * V / 12)"
                : (Shooter.ffVoltageComp ? "FF-ONLY 50ms raw clamped 9-14V (u = power * V / 12)"
                : "OFF (raw motor power, no 12/V scaling)");
        String vcHeader = String.format(Locale.US, "Shooter.ffVoltageComp = %b, voltageComp = %b (nominalVoltage = %.1f V; %s)\n%s",
                Shooter.ffVoltageComp, Shooter.voltageComp, Shooter.nominalVoltage, vcMode,
                saveLine.isEmpty() ? "" : "Auto-save: " + saveLine + "\n");
        files.writeSummary(vcHeader + core.summary());
        summaryWritten = true;
    }

    @Override
    public void stop() {
        try {
            if (core != null && core.running()) core.abort("OpMode stopped");
            shooter.stop();
            shooter.update(hubs.voltage(), false);
            funnel.setPower(0.0);
            funnel.update();
            if (gate != null && gate.isCommanded()) gate.close();
            intake.stop();
            intake.update();
        } finally {
            restoreStatics();
            saved = null;
            writeSummary();
            if (files != null) files.close();
        }
    }

    /** Buffered CSV + summary writer; disk work runs on one background thread and never throws into the loop. */
    private static final class Files {
        private final ExecutorService io = Executors.newSingleThreadExecutor();
        private final File csv;
        private final File summary;
        final String summaryName;
        private StringBuilder buf = new StringBuilder();
        volatile String error;

        Files(String stamp) {
            csv = new File(DIR, stamp + "-tunar.csv");
            summary = new File(DIR, stamp + "-summary.txt");
            summaryName = "zaganos/shooter_tune/" + summary.getName();
        }

        void append(String s) {
            buf.append(s);
            if (buf.length() > 32_000) flush();
        }

        void flush() {
            if (buf.length() == 0) return;
            final String chunk = buf.toString();
            buf = new StringBuilder();
            submit(() -> write(csv, chunk, true));
        }

        void writeSummary(final String text) {
            submit(() -> write(summary, text, false));
        }

        void close() {
            flush();
            io.shutdown(); // queued writes still finish
        }

        private void submit(Runnable r) {
            try {
                io.execute(r);
            } catch (RuntimeException e) {
                error = "writer stopped: " + e;
            }
        }

        private void write(File f, String text, boolean append) {
            try {
                if (!DIR.isDirectory() && !DIR.mkdirs()) throw new IOException("cannot create " + DIR);
                try (Writer w = new FileWriter(f, append)) {
                    w.write(text);
                }
            } catch (IOException | RuntimeException e) {
                error = f.getName() + ": " + e.getMessage();
            }
        }
    }
}
