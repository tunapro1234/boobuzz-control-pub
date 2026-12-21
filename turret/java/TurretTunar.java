/*
 * ============================================================================
 * REFERENCE CODE ONLY — NOT A STANDALONE DROP-IN LIBRARY (FTC #25577 ZAGANOS)
 * ============================================================================
 * This OpMode is a reference snapshot from Team #25577's CR-servo TurretTunar.
 * It depends on team-specific classes that you must stub, replace, or delete:
 *   - com.bylazar.configurables.annotations.Configurable (Panels annotation)
 *   - org.firstinspires.ftc.teamcode.config.{RobotConstants, Commands, Settings}
 *   - org.firstinspires.ftc.teamcode.robot.{Hubs, Tele}
 *   - org.firstinspires.ftc.teamcode.subsystems.{FlowerIntake, Hood, Shooter, simple.Turret}
 *   - org.firstinspires.ftc.teamcode.tuning.TurretTunarCore
 *
 * CRITICAL SAFETY WARNING — WIDE DEFAULT SWEEP LIMITS (+-180 DEG!):
 *   Pressing START automatically chains SERVO -> FF -> VEL -> POS -> SHOOTER
 *   sweeps up to +-180 deg (abort +-190 deg). YOU MUST configure YOUR robot's
 *   physical soft stops and clear hood/cable obstructions BEFORE running, or
 *   you WILL rip cables and smash mechanical hard stops!
 * ============================================================================
 */
package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.Commands;
import org.firstinspires.ftc.teamcode.config.Settings;
import org.firstinspires.ftc.teamcode.robot.Hubs;
import org.firstinspires.ftc.teamcode.robot.Tele;
import org.firstinspires.ftc.teamcode.subsystems.FlowerIntake;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.simple.Turret;
import org.firstinspires.ftc.teamcode.tuning.TurretTunarCore;
import org.firstinspires.ftc.teamcode.tuning.TurretTunarCore.Stage;
import org.firstinspires.ftc.teamcode.tuning.TurretTunarCore.State;
import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileWriter;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * TEST 2 - Turret tunar: the single turret tuner for the Cascade + Motion Profile + Velocity FF controller.
 * Fully automatic on START (no joystick required): runs FF -> VEL -> POS -> SHOOTER back-to-back and
 * automatically saves suggested parameters to tunable.json after every stage.
 *
 * Stages (tuning/TurretTunarCore):
 *   FF      adaptive binary-search open-loop sweep (0.08..1.0 always measured up to 1.0 + midpoint refinement) ->
 *           auto-selects TABLE vs RATIONAL FF via LOOCV, kS, maxVelDegS, accelDegS2, decelDegS2, deadTimeSec, SIMC velKP seed
 *   VEL     one-way inner velocity loop runs (no reverse gear shock) -> velKP
 *   POS     steps 30/60/120/180 both ways (decelDegS2 x posKP grid) -> decelDegS2, posKP
 *   SHOOTER shooter at TurretTunarCore.shooterRpm (1200): FF scale + steps + 90/180 deg/s tracking sweep (saves trims if needed)
 *   AB      optional A/B comparisons (run via d-pad or /api/cmd "ab"); A/save writes suggested B values
 *
 * Every motion stays inside +-180 deg; |angle| > 190 = power 0, stage aborts (and stops auto chain).
 * INIT: turret by hand facing FRONT (zero taken at INIT). START runs full AUTO chain; STOP or B = instant abort.
 * Remote (AyarServer.REMOTE_OPMODES): /api/opmode init + start; then
 * /api/cmd {"opMode":"TEST 2 - Turret tunar","cmd":"auto"|"ff"|"vel"|"pos"|"shooter"|"ab"|"abort"|"save"}.
 * On START, the hood is moved to hoodHoldPos (0.35, clear of the turret; uncommanded in INIT). Shooter spins only in the SHOOTER stage.
 * CSV + summary: /sdcard/FIRST/zaganos/turret_tunar/<time>-<stage>.csv (+ .txt)
 *
 * LIVE TARGET TEST (after START, whenever no stage is running, e.g. after AUTO finished and saved), with the saved
 * settings: d-pad UP 0, LEFT +90, RIGHT -90, DOWN 180 (+180 or -180, the side nearer the current angle). Remote:
 * /api/cmd {"cmd":"goto","deg":90} (clipped to +-180). |angle| > 190 = power 0 (same guard as the stages); the turret's
 * own stall guard stays on. B = turret.stop() at once. X = full AUTO tune again. Every move is one row in
 * /sdcard/FIRST/zaganos/turret_tunar/<time>-live.csv (target, settle time, overshoot, final error, reversals).
 * (Stage selection with the d-pad is on the INIT screen only.)
 */
@Configurable
@TeleOp(name = "TEST 2 - Turret tunar", group = "Test")
public class TurretTunar extends OpMode {
    public static final File DIR = new File(AppUtil.FIRST_FOLDER, "zaganos/turret_tunar");
    /** Hood servo position held on START so the hood stays clear of the turret during tuning. */
    public static double hoodHoldPos = 0.35;
    private static final Stage[] AUTO_CHAIN = { Stage.SERVO, Stage.FF, Stage.VEL, Stage.POS, Stage.SHOOTER };

    private Hubs hubs;
    private Turret turret;
    private Shooter shooter;
    private Hood hood;
    private FlowerIntake flowerIntake;
    private TurretTunarCore core;
    private Telemetry t;
    private int sel = 0; // 0 = AUTO (FF->VEL->POS->SHOOTER), 1..N = single Stage.values()[sel - 1]
    private int autoIdx = -1;
    private boolean autoStopped;
    private State last = State.IDLE;
    private boolean saved;
    private String fileLine = "-", saveLine = "";
    private final List<String> savedLog = new ArrayList<>();
    private final ElapsedTime clock = new ElapsedTime();
    // live target test (after the tune, core not running)
    private static final double LIVE_ABORT_DEG = RobotConstants.TURRET_TUNER_ABORT_DEG,
            LIVE_MAX_TARGET = RobotConstants.TURRET_TUNER_RUN_END_DEG,
            LIVE_MOVE_SEC = 4.0, LIVE_SETTLED_SEC = 0.5;
    private static final double STICK_DEADBAND = 0.35;
    private double liveTgt = Double.NaN, liveFrom, liveT0, liveOver, liveSettle, liveInSince, liveMaxV, liveVelSign;
    private double liveLastT = Double.NaN, lastStickDeg = Double.NaN;
    private boolean stickActive = false;
    private int liveRev, liveMoves;
    private boolean liveLogged = true;
    private String liveLine = "", liveLast = "-";
    private File liveFile;

    @Override
    public void init() {
        hubs = new Hubs(hardwareMap);
        turret = new Turret(hardwareMap);
        shooter = new Shooter(hardwareMap);
        hood = new Hood(hardwareMap);
        flowerIntake = new FlowerIntake(hardwareMap);
        core = new TurretTunarCore(turret, new TurretTunarCore.Wheel() {
            public void setRpm(double rpm) { if (rpm > 0) shooter.setTargetRpm(rpm); else shooter.stop(); }
            public double rpm() { return shooter.rpm(); }
            public boolean ready() { return shooter.isReady(); }
        });
        t = Tele.joined(telemetry);
    }

    @Override
    public void init_loop() {
        hubs.update();
        pick();
        if (gamepad1.yWasPressed()) cycleControlMode();
        t.addLine(String.format(Locale.US, "!! Turret must face FRONT by hand now (zero at INIT). Stays inside +-%.0f deg.", LIVE_MAX_TARGET));
        t.addLine(turret.zeroLine());
        t.addData("ControlMode (Y to switch)", Turret.controlMode.name());
        t.addLine("AUTO on START: runs SERVO -> FF -> VEL -> POS -> SHOOTER and saves after each stage (no joystick needed).");
        stageMenu();
        t.addLine("Press START to begin. Y = switch mode (SMITH_DOB / SMITH / CASCADE). STOP or B = instant abort.");
        t.update();
    }

    @Override
    public void start() {
        if (hood != null) hood.set(hoodHoldPos);
        if (flowerIntake != null) flowerIntake.close();
        turret.onStart();
        clock.reset();
        savedLog.clear();
        autoStopped = false;
        int liveIdx = Stage.values().length + 1;
        if (sel == 0) {
            autoIdx = 0;
            run(AUTO_CHAIN[0]);
        } else if (sel == liveIdx) {
            autoIdx = -1;
            last = State.DONE;
        } else {
            autoIdx = -1;
            run(Stage.values()[sel - 1]);
        }
    }

    @Override
    public void loop() {
        hubs.update();
        shooter.update(hubs.rawVoltage() > 1.0 ? hubs.rawVoltage() : hubs.voltage());
        turret.setShooterRpm(shooter.rpm());
        turret.update();
        boolean save = gamepad1.aWasPressed(), again = gamepad1.xWasPressed();
        boolean startAuto = false, startSingle = false;
        if (gamepad1.bWasPressed()) {
            autoIdx = -1;
            core.abort("B pressed");
            turret.stop();
            liveEnd("B stop");
            liveTgt = Double.NaN;
        }
        double gotoDeg = Double.NaN;
        JSONObject c;
        while ((c = Commands.poll()) != null) {
            String k = c.optString("cmd", "");
            if (k.equals("abort")) {
                autoIdx = -1;
                core.abort("remote abort");
            } else if (k.equals("save")) {
                save = true;
            } else if (k.equalsIgnoreCase("mode") && c.has("value")) {
                setControlMode(c.optString("value", ""));
            } else if (k.equalsIgnoreCase("goto") && c.has("deg")) {
                gotoDeg = c.optDouble("deg", Double.NaN);
            } else if ((k.equalsIgnoreCase("auto") || k.equalsIgnoreCase("all")) && !core.running()) {
                sel = 0;
                startAuto = true;
            } else {
                for (Stage s : Stage.values()) {
                    if (k.equalsIgnoreCase(s.name()) && !core.running()) {
                        sel = s.ordinal() + 1;
                        startSingle = true;
                    }
                }
            }
        }
        if (!core.running()) {
            if (gamepad1.yWasPressed()) cycleControlMode();
            if (again) sel = 0; // X = full AUTO tune again
            if (startAuto || (again && sel == 0)) {
                liveEnd("tune restarted");
                liveTgt = Double.NaN;
                savedLog.clear();
                autoStopped = false;
                autoIdx = 0;
                run(AUTO_CHAIN[0]);
            } else if (startSingle || again) {
                autoStopped = false;
                autoIdx = -1;
                run(Stage.values()[sel - 1]);
            } else if (save && core.state() == State.DONE && !core.suggest().isEmpty() && !saved) {
                apply();
            }
        }
        core.update(clock.seconds(), hubs.voltage());
        if (core.state() != last && !core.running()) {
            writeCsv();
            if (core.state() == State.DONE) {
                boolean autoOk = true;
                Stage st = core.stage();
                boolean mustSuggest = st == Stage.FF || st == Stage.VEL || st == Stage.POS;
                if (st == Stage.SERVO) {
                    saveLine = "SERVO: PASS (both turret1 & turret2 OK)";
                    savedLog.add(saveLine);
                } else if (st != Stage.AB) {
                    if (!core.suggest().isEmpty()) {
                        autoOk = apply();
                    } else if (mustSuggest) {
                        autoOk = false;
                        saveLine = st.name() + " FAILED: no valid suggestions (AUTO stopped)";
                        savedLog.add(saveLine);
                        RobotLog.ii("TARETTUNAR", saveLine);
                    } else {
                        String msg = st.name() + ": no changes needed";
                        saveLine = msg;
                        savedLog.add(msg);
                    }
                }
                if (autoIdx >= 0 && autoOk && autoIdx + 1 < AUTO_CHAIN.length) {
                    autoIdx++;
                    run(AUTO_CHAIN[autoIdx]);
                } else {
                    if (autoIdx >= 0 && !autoOk) autoStopped = true;
                    autoIdx = -1;
                }
            } else {
                autoIdx = -1;
            }
        }
        last = core.state();
        if (!core.running() && (core.state() != State.IDLE || sel == Stage.values().length + 1)) liveTest(gotoDeg);

        if (autoIdx >= 0) {
            t.addData("Auto", String.format(Locale.US, "%d/%d (%s) - auto-saves after each stage",
                    autoIdx + 1, AUTO_CHAIN.length, AUTO_CHAIN[autoIdx].name()));
        } else if (autoStopped) {
            t.addData("Auto", "STOPPED (stage failed / not saved)");
        } else if (core.state() == State.DONE && sel == 0) {
            t.addData("Auto", "ALL STAGES DONE & SAVED");
        } else if (core.state() == State.ABORTED) {
            t.addData("Auto", "ABORTED (stopped)");
        }
        t.addData("Stage", core.stateLine());
        t.addData("Turret", String.format(Locale.US, "%.1f deg, %.0f (cmd %.0f) deg/s, pwr %.2f (ff %.2f), %s",
                turret.angleDeg(), turret.velocityDegPerSec(), turret.commandedVelDegPerSec(), turret.power(), turret.ffPowerLast(), turret.mode()));
        t.addData("Gains", turret.gainLine());
        t.addData("Battery", String.format(Locale.US, "%.2f V", hubs.voltage()));
        for (String s : savedLog) t.addLine("[SAVE] " + s);
        for (String s : core.summary()) t.addLine(s);
        if (!core.running()) {
            if (core.state() == State.DONE && !core.suggest().isEmpty() && !saved) {
                t.addLine("A = save (old -> new):");
                for (String s : core.diffLines()) t.addLine("  " + s);
            }
            if (!saveLine.isEmpty()) t.addLine(saveLine);
            t.addLine("LIVE: RIGHT STICK (up 0 / left +90 / right -90 / down 180) | d-pad | Y mode (" + Turret.controlMode.name() + ") | B stop | X AUTO");
            if (!liveLine.isEmpty()) t.addLine(liveLine);
            t.addLine("last move: " + liveLast);
        }
        t.addData("File", fileLine);
        t.update();
    }

    // ------------------------------------------------------------------ live 2D right stick (unit circle) + d-pad target test
    private void liveTest(double remoteDeg) {
        double a = turret.angleDeg(), v = turret.velocityDegPerSec(), now = clock.seconds();
        double dt = Double.isNaN(liveLastT) ? 0.015 : Math.max(0.001, Math.min(0.1, now - liveLastT));
        liveLastT = now;
        // 2D Right Stick unit circle: UP = 0, LEFT = +90, RIGHT = -90, DOWN = +-180 (continuous 360 deg, cable-safe +-180)
        double rx = gamepad1.right_stick_x, ry = gamepad1.right_stick_y;
        double r = Math.hypot(rx, ry);
        if (r > STICK_DEADBAND) {
            double rawDeg = Math.toDegrees(Math.atan2(-rx, -ry)); // UP(0,-1)->0, LEFT(-1,0)->+90, RIGHT(1,0)->-90
            double ref = Double.isNaN(liveTgt) ? a : liveTgt;
            double near = ref + Turret.wrap180(rawDeg - ref);
            if (near > LIVE_MAX_TARGET) near -= 360.0;
            if (near < -LIVE_MAX_TARGET) near += 360.0;
            near = Math.max(-LIVE_MAX_TARGET, Math.min(LIVE_MAX_TARGET, near));
            if (Math.abs(a) > LIVE_ABORT_DEG && Math.signum(near - a) == Math.signum(a)) {
                turret.stop();
                liveLine = String.format(Locale.US, "LIVE LIMIT: at %.1f deg (aim inside +-%.0f to pull back)", a, LIVE_MAX_TARGET);
                return;
            }
            double stickVel = 0.0;
            if (stickActive && !Double.isNaN(lastStickDeg)) {
                double dDeg = near - lastStickDeg;
                if (Math.abs(dDeg) < 12.0) {
                    stickVel = Math.max(-180.0, Math.min(180.0, dDeg / dt));
                }
            }
            if (!stickActive) {
                liveEnd("stick took over");
                stickActive = true;
            }
            lastStickDeg = near;
            liveTgt = near;
            turret.setTestParams(null);
            turret.setTargetDeg(liveTgt);
            turret.setTargetVelocity(Math.abs(stickVel) > 15.0 ? stickVel : 0.0);
            liveLogged = true;
            liveLine = String.format(Locale.US, "STICK %+.0f deg  ang %.1f  err %+.1f  vel %.0f (sVel %.0f) | pwr %+.3f  %s",
                    liveTgt, a, liveTgt - a, v, stickVel, turret.power(), turret.mode());
            return;
        } else if (stickActive) {
            stickActive = false;
            lastStickDeg = Double.NaN;
            turret.setTargetVelocity(0.0);
            turret.setTargetDeg(liveTgt);
            liveFrom = a; liveT0 = now; liveOver = 0.0; liveSettle = Double.NaN; liveInSince = -1;
            liveMaxV = 0.0; liveVelSign = 0.0; liveRev = 0; liveLogged = false;
        }
        if (Math.abs(a) > LIVE_ABORT_DEG && (Double.isNaN(liveTgt) || Math.signum(liveTgt - a) == Math.signum(a))) {
            turret.stop();
            liveEnd(String.format(Locale.US, "ABORT past +-%.0f", LIVE_ABORT_DEG));
            liveTgt = Double.NaN;
            liveLine = String.format(Locale.US, "LIVE ABORT: at %.1f deg (past +-%.0f): power 0 (aim back inside to recover)", a, LIVE_ABORT_DEG);
            return;
        }
        double want = Double.NaN;
        if (gamepad1.dpadUpWasPressed()) want = 0.0;
        else if (gamepad1.dpadLeftWasPressed()) want = 90.0;
        else if (gamepad1.dpadRightWasPressed()) want = -90.0;
        else if (gamepad1.dpadDownWasPressed()) want = a >= 0.0 ? Math.min(180.0, LIVE_MAX_TARGET) : -Math.min(180.0, LIVE_MAX_TARGET);
        else if (!Double.isNaN(remoteDeg)) want = Math.max(-LIVE_MAX_TARGET, Math.min(LIVE_MAX_TARGET, remoteDeg));
        if (!Double.isNaN(want)) {
            liveEnd("interrupted");
            turret.setTestParams(null); // the saved (static) settings
            turret.setTargetVelocity(0.0);
            turret.setTargetDeg(want);
            liveTgt = want; liveFrom = a; liveT0 = now; liveOver = 0.0; liveSettle = Double.NaN; liveInSince = -1;
            liveMaxV = 0.0; liveVelSign = 0.0; liveRev = 0; liveLogged = false;
        }
        if (Double.isNaN(liveTgt)) { liveLine = "LIVE: idle (d-pad or right stick X)"; return; }
        double err = liveTgt - a, d = Math.signum(liveTgt - liveFrom);
        if (d != 0.0) liveOver = Math.max(liveOver, d * (a - liveTgt));
        liveMaxV = Math.max(liveMaxV, Math.abs(v));
        if (!liveLogged && Math.abs(v) > 3.0) {
            double sg = Math.signum(v);
            if (liveVelSign != 0.0 && sg != liveVelSign) liveRev++;
            liveVelSign = sg;
        }
        boolean in = Math.abs(err) <= Turret.toleranceDeg && turret.mode() == Turret.Mode.HOLD;
        if (in) {
            if (liveInSince < 0) liveInSince = now;
            if (Double.isNaN(liveSettle)) liveSettle = now - liveT0;
        } else {
            liveInSince = -1;
            if (!liveLogged) liveSettle = Double.NaN; // left the band again: not settled yet
        }
        if (!liveLogged && ((liveInSince >= 0 && now - liveInSince >= LIVE_SETTLED_SEC) || now - liveT0 > LIVE_MOVE_SEC))
            liveEnd(liveInSince >= 0 ? "settled" : "NOT settled in 4 s");
        liveLine = String.format(Locale.US, "LIVE tgt %+.0f  ang %.1f  err %+.1f  over %.1f  settle %s  | ff %+.3f p %+.3f i %+.3f d %+.3f = %+.3f  %s",
                liveTgt, a, err, liveOver, Double.isNaN(liveSettle) ? "-" : String.format(Locale.US, "%.2f s", liveSettle),
                turret.ffPowerLast(), turret.velPPower(), turret.velIPower(), turret.velDPower(), turret.power(), turret.mode());
    }

    /** Close the current live move: one row in the live CSV. */
    private void liveEnd(String result) {
        if (liveLogged || Double.isNaN(liveTgt)) return;
        liveLogged = true;
        liveMoves++;
        double a = turret.angleDeg(), dur = clock.seconds() - liveT0;
        liveLast = String.format(Locale.US, "#%d %+.0f -> %+.0f: settle %s, over %.1f, final err %+.2f, rev %d (%s)", liveMoves, liveFrom, liveTgt,
                Double.isNaN(liveSettle) ? "-" : String.format(Locale.US, "%.2f s", liveSettle), liveOver, liveTgt - a, liveRev, result);
        try {
            if (liveFile == null) {
                if (!DIR.isDirectory() && !DIR.mkdirs()) throw new java.io.IOException("cannot create " + DIR);
                liveFile = new File(DIR, new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new Date()) + "-live.csv");
                try (FileWriter w = new FileWriter(liveFile)) {
                    w.write("move,t,from_deg,target_deg,settle_s,overshoot_deg,final_err_deg,reversals,max_abs_vel,duration_s,volt,result,gains\n");
                }
            }
            try (FileWriter w = new FileWriter(liveFile, true)) {
                w.write(String.format(Locale.US, "%d,%.2f,%.2f,%.1f,%s,%.2f,%.2f,%d,%.0f,%.2f,%.2f,%s,\"%s\"\n", liveMoves, clock.seconds(), liveFrom, liveTgt,
                        Double.isNaN(liveSettle) ? "" : String.format(Locale.US, "%.3f", liveSettle), liveOver, liveTgt - a, liveRev, liveMaxV, dur,
                        hubs.voltage(), result, turret.gainLine()));
            }
            fileLine = liveFile.getPath();
        } catch (Exception e) {
            fileLine = "LIVE WRITE ERROR: " + e.getMessage();
        }
    }

    private void run(Stage s) {
        saved = false;
        saveLine = "";
        core.start(s, clock.seconds());
    }

    private void pick() {
        int n = Stage.values().length + 2;
        if (gamepad1.dpadUpWasPressed()) sel = (sel + n - 1) % n;
        if (gamepad1.dpadDownWasPressed()) sel = (sel + 1) % n;
    }

    private void cycleControlMode() {
        Turret.ControlMode[] vals = Turret.ControlMode.values();
        Turret.ControlMode cur = Turret.controlMode != null ? Turret.controlMode : Turret.ControlMode.SMITH_DOB;
        setControlMode(vals[(cur.ordinal() + 1) % vals.length].name());
    }

    private void setControlMode(String name) {
        try {
            Turret.ControlMode m = Turret.ControlMode.valueOf(name.trim().toUpperCase(Locale.US));
            Turret.controlMode = m; // @CodeOnly: live test switch only (not persisted to tunable.json)
            saveLine = "MODE (LIVE): " + m.name();
            RobotLog.ii("TARETTUNAR", saveLine);
        } catch (Exception ex) {
            saveLine = "MODE ERROR: " + ex.getMessage();
        }
    }

    private void stageMenu() {
        String[] text = {
                "AUTO: SERVO -> FF -> VEL -> POS -> SHOOTER (default, auto-saves after every stage)",
                "SERVO: turret1 alone -> stop -> turret2 alone (verify both servos turn same dir)",
                "FF: adaptive open-loop 0.08..1.0 -> auto TABLE vs RATIONAL FF, maxVel, accel, decel, td, smithDelay",
                "VEL: one-way velocity holds (no reverse shock) -> velKP, coastSec, smithTauBrake",
                "POS: steps 30/60/120/180 both ways (decel x posKP) -> decelDegS2, posKP",
                String.format(Locale.US, "SHOOTER: %.0f rpm check (FF scale + steps + 90/180 deg/s tracking)", TurretTunarCore.shooterRpm),
                "AB: today (A) vs alternative (B) interleaved x3 (manual A = save)",
                "LIVE: skip tune, go straight to unit-circle right stick / d-pad / Y mode switch"
        };
        for (int j = 0; j < text.length; j++) t.addLine((j == sel ? "> " : "  ") + text[j]);
    }

    /** Writes only this stage's tunable suggestions into the live statics, then saves. */
    private boolean apply() {
        try {
            List<String> written = new ArrayList<>();
            for (Map.Entry<String, Object> e : core.suggest().entrySet()) {
                Object v = e.getValue();
                if (v instanceof double[]) {
                    JSONArray a = new JSONArray();
                    for (double d : (double[]) v) a.put(d);
                    v = a;
                } else if (v instanceof Enum<?>) {
                    v = ((Enum<?>) v).name();
                }
                try {
                    Settings.set(e.getKey(), v);
                    written.add(e.getKey());
                } catch (IllegalArgumentException ignored) {
                    // @CodeOnly field suggested by AB/SHOOTER stage: leave in code
                }
            }
            if (written.isEmpty()) {
                saved = false;
                saveLine = core.stage().name() + " NOT SAVED: no writable settings";
                savedLog.add(saveLine);
                RobotLog.ii("TARETTUNAR", saveLine);
                return false;
            }
            Settings.save();
            saved = true;
            saveLine = core.stage().name() + " SAVED: " + String.join(", ", written);
            savedLog.add(saveLine);
            RobotLog.ii("TARETTUNAR", saveLine);
            return true;
        } catch (Exception ex) {
            saved = false;
            saveLine = core.stage().name() + " SAVE ERROR: " + ex.getMessage();
            savedLog.add(saveLine);
            RobotLog.ii("TARETTUNAR", saveLine);
            return false;
        }
    }

    private void writeCsv() {
        File f = new File(DIR, new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new Date()) + "-" + core.stage().name().toLowerCase(Locale.US) + ".csv");
        try {
            if (!DIR.isDirectory() && !DIR.mkdirs()) throw new java.io.IOException("cannot create " + DIR);
            try (FileWriter w = new FileWriter(f)) { w.write(core.csv()); }
            try (FileWriter w = new FileWriter(new File(f.getPath().replace(".csv", ".txt")))) { w.write(String.join("\n", core.summary()) + "\n"); }
            fileLine = f.getPath();
        } catch (Exception e) {
            fileLine = "WRITE ERROR: " + e.getMessage();
        }
    }

    @Override
    public void stop() {
        autoIdx = -1;
        if (core != null && core.running()) { core.abort("OpMode stopped"); writeCsv(); }
        liveEnd("OpMode stopped");
        if (turret != null) turret.stop();
        if (shooter != null) shooter.stop();
    }
}
