/*
 * ============================================================================
 * REFERENCE CODE ONLY — NOT A STANDALONE DROP-IN LIBRARY (FTC #25577 ZAGANOS)
 * ============================================================================
 * This file is a reference snapshot from Team #25577's CR-servo TurretTunar.
 * It depends on team-specific classes that you must stub, replace, or delete:
 *   - org.firstinspires.ftc.teamcode.config.{RobotConstants, CodeOnly, Doc}
 *   - org.firstinspires.ftc.teamcode.subsystems.simple.Turret
 *
 * CRITICAL SAFETY WARNING — WIDE DEFAULT SWEEP LIMITS (+-180 DEG!):
 *   TurretTunarCore defaults to wide sweep bounds (RUN_END/START up to +-180 deg,
 *   ABORT_DEG = +-190 deg) and drives open-loop sweeps up to 1.0 servo power.
 *   YOU MUST set RobotConstants soft stops (RUN_END, HOLD_MAX, ABORT_DEG, START)
 *   and Turret.minDeg/maxDeg to YOUR robot's safe mechanical window BEFORE
 *   running, or you WILL rip cables and smash mechanical hard stops!
 * ============================================================================
 */
package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.CodeOnly;
import org.firstinspires.ftc.teamcode.config.Doc;
import org.firstinspires.ftc.teamcode.subsystems.simple.Turret;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * The 4 stages of "TEST 2 - Turret tunar" (opmodes/test/TurretTunar) without hardware, so tools/taret/simbasit drives
 * the exact same code. Every loop: turret.update() first, then update(now, volts). Static Turret.* settings are NEVER
 * mutated here: candidate parameters go through Turret.setTestParams(...) and suggestions are collected in suggest();
 * the OpMode writes them ONLY on A.
 *
 *   FF      first a slow continuous breakaway ramp per direction (0 -> 0.15 at 0.05/s, 3 angles inside +-70, no pulsing:
 *           stops at the first sustained motion > 5 deg/s) -> measured kS per direction; then an
 *           adaptive binary-search open-loop sweep (coarse 0.02..1.0 always measured all the way to 1.0 + up to 2 midpoint
 *           refinement rounds around breakaway knees, steep speed jumps, and nonlinear curvature). Fits BOTH directional
 *           piecewise-linear lookup table (TABLE) AND smooth saturation curve (RATIONAL: kS + k*v/(Vsat - v)), compares
 *           them via Leave-One-Out Cross-Validation (LOOCV), automatically picks the better FF model, and carries it
 *           forward in-session to VEL / POS / SHOOTER. Speeds are measured only inside |angle| <= 70 (symmetric for both
 *           directions); an angular friction map (-120/-60/0/+60/+120) at a low and a mid power goes to the summary.
 *           kS per direction = MEASURED breakaway power (ramp; else the lowest sweep power that kept moving), no floor;
 *           RATIONAL k / Vsat are fitted per direction on the moving points with that kS held fixed (a free intercept
 *           extrapolated from the moving points lands far too low: speed jumps 0 -> ~120 deg/s just above breakaway). Also measures top speed ->
 *           maxVelDegS (0.92 x top) and satPower (lowest power at 95% of top), accelDegS2, decelDegS2, deadTimeSec,
 *           and FOPDT (K, tau, td) -> SIMC velKP seed. Sub-breakaway powers: one continuous attempt per power and
 *           direction, cut after 0.8 s under 40 deg/s, power 0 (no reverse brake pulse), never repeated.
 *   VEL     inner velocity loop test & velKP tuning (one-way velocity holds across the safe runway, coast to stop — no
 *           reverse gear shock), measured inside |angle| <= 80: velKP = 0 (pure FF) + 0.5x/1x/1.5x/2.5x SIMC seed (max
 *           0.004). A non-zero candidate that passes always beats velKP 0.
 *   POS     outer profile step tuning (30/60/120/180 deg steps both ways): decelDegS2 scale (0.6/0.8/1.0) x posKP
 *           (3.0/5.0/7.0). Picks fastest settling with overshoot <= 3.0 deg and zero stall.
 *   SHOOTER shooter at shooterRpm (1200): measures shooter-ON FF ratio (shooterFfScalePos/Neg), runs shooter-ON step
 *           comparison (base vs gentler decel/posKP), and runs 90/180 deg/s triangle tracking sweeps (RMS + on-target %).
 *           Suggests separate shooter-ON trims ONLY when shooter-ON meaningfully differs from shooter-OFF.
 *
 *   AB      A/B comparisons of questionable controller choices (Turret A/B options), A = today, B = the alternative,
 *           runs interleaved A,B,A,B,A,B with the same scripted moves (steps 3/5/7/10/30/90 out and back, or 15/25/35/90
 *           deg/s tracking sweeps over +-45). Prints a metric table with the winner per metric; suggests B only when it
 *           wins clearly (>= 2 more metrics, no more stalls / tik-tik aborts). Nothing is applied unless A is pressed.
 *
 * SAFETY: every target inside +-170 deg, runs brake before +-180 deg (dynamic dead-time + braking margin), |angle| > 190
 * = power 0 and stage aborts; stall (|power| > 0.2 and < 5 deg/s for 0.3 s) aborts; no crawl under 40 deg/s; no hood
 * commands.
 * CSV per loop: t, loop_ms, volt, shooter_rpm, power, ff_power, angle, vel, v_cmd, target, target_vel, turret_target_vel, mode, phase.
 */
public class TurretTunarCore {
    @Doc(value = "TEST 2 - Turret tunar, SHOOTER stage: shooter wheel speed while the turret is measured (match speed)", unit = "rpm")
    public static double shooterRpm = 1200.0;

    @CodeOnly @Doc(value = "TEST 2 - Turret tunar, AB stage: 0 = all comparisons, 1..6 = only that one (1 approach floor + coast cut, 2 slow-target wait, 3 HOLD deadband, 4 reverse braking, 5 braking FF cut, 6 velKI tuned vs 0)")
    public static int abOnly = 0;

    public enum Stage { SERVO, FF, VEL, POS, SHOOTER, AB }
    public enum State { IDLE, RUNNING, DONE, ABORTED }

    /** Shooter wheel, for the SHOOTER stage. */
    public interface Wheel { void setRpm(double rpm); double rpm(); boolean ready(); }

    static final double RUN_END = RobotConstants.TURRET_TUNER_RUN_END_DEG,
            ABORT_DEG = RobotConstants.TURRET_TUNER_ABORT_DEG,
            HOLD_MAX = RobotConstants.TURRET_TUNER_HOLD_MAX_DEG,
            START = RobotConstants.TURRET_TUNER_START_DEG;
    // Single-servo diagnostic check (Stage.SERVO): turret1 alone -> full stop -> turret2 alone -> full stop
    static final double SERVO_PWR = 0.30, SERVO_MAX_DEG = 25.0, SERVO_RUN_SEC = 0.70;
    static final double SERVO_PAUSE_SEC = 0.80, SERVO_SETTLE_SEC = 0.40;
    static final double SERVO_MIN_MOVE_DEG = 4.0, SERVO_MIN_PEAK_VEL = 15.0;
    static final double VEL_START = 140.0, VEL_WIN = 80.0, VEL_END = 110.0;
    static final double FF_WIN = 70.0; // FF / SHOOTER FF speed window |angle| <= this (symmetric: same track both ways)
    // Adaptive FF: coarse sweep first, then binary-search midpoint refinement around knees/jumps
    static final double[] FF_COARSE = {0.02, 0.04, 0.06, 0.08, 0.12, 0.18, 0.28, 0.40, 0.55, 0.75, 1.0};
    // Breakaway ramp (FF stage start): {direction, start angle}; one slow continuous ramp each, no pulsing
    static final double[][] BK_RUNS = {{1, -55}, {-1, 55}, {1, -5}, {-1, 5}, {1, 45}, {-1, -45}};
    static final double BK_RATE = 0.05, BK_CAP = 0.15, BK_MOVE_V = 5.0, BK_SUSTAIN = 0.10;
    static final double BK_HOLD = 0.30;    // s: after breakaway keep that SAME power (no step) to see the slowest continuous speed
    static final double BK_MAX_TRAVEL = 45.0;
    // Angular friction map bins (deg), +-FRIC_HALF around each
    static final double[] FRIC_BINS = {-120, -60, 0, 60, 120};
    static final double FRIC_HALF = 15.0;
    static final double[] SH_FALLBACK_POWERS = {0.14, 0.24, 0.36, 0.50};
    static final int FF_REPS = 2;
    static final int MAX_REFINE_ROUNDS = 6;
    static final int MAX_FF_POWERS = 30;
    static final double MIN_POWER_GAP = 0.002;
    static final double JUMP_REFINE_DPS = 12.0;
    static final double SLOPE_REFINE = 1200.0; // deg/s per power (|dv/dp| derivative trigger)
    static final double SAT_GROWTH = 1.025; // < 2.5% speed growth in both directions = saturated
    static final double[] VEL_FALLBACK = {0.0, 0.0004, 0.0008, 0.0015, 0.0025};
    static final double[] VEL_SCALES = {0.5, 1.0, 1.5, 2.5};
    static final double VEL_KP_MAX = 0.004;
    static final double[] DECEL_SCALES = {0.6, 0.8, 1.0};
    static final double[] POS_KPS = {6.0, 10.0, 14.0};
    static final double[] STEP_SEQ = {-15, 15, -15, -30, 30, -30, -60, 60, -60, -90, 90, -90}; // 30/60/120/180 both ways
    static final double[] SH_STEP_SEQ = {-30, 30, -30, -90, 90, -90}; // 60/180 both ways (faster while shooter spins)
    static final double STALL_P = 0.2, STALL_V = 5.0, STALL_SEC = 0.3, CRAWL_V = 8.0;
    static final int MAX_ROWS = 140000;

    private final Turret t;
    private final Wheel wheel;
    private Stage stage = Stage.FF;
    private State state = State.IDLE;
    private final StringBuilder csv = new StringBuilder();
    private int rows;
    private final List<String> summary = new ArrayList<>();
    private final Map<String, Object> suggest = new LinkedHashMap<>();
    private double stageT0, now, phaseT0, stallT = -1, settleSince = -1, tgt = Double.NaN, tgtVel;
    private double loopSum, maxLoopSec, lastNow = Double.NaN;
    private int phase, loops, part; // SHOOTER: 0 spin-up, 1 FF, 2 steps, 3 tracking sweep

    /** In-session results carried from FF -> VEL -> POS -> SHOOTER within this tuner instance. */
    Turret.TestParams lastFfParams;
    double[] lastFfActivePowers;
    double lastDeadSec = Double.NaN;
    double lastDecel = Double.NaN;
    double lastPosKP = Double.NaN;
    double lastVelKP = Double.NaN;
    double lastCoastSec = Double.NaN;
    double lastSmithDelay = Double.NaN;
    double lastSmithTauAcc = Double.NaN;
    double lastSmithTauBrake = Double.NaN;
    double lastSimcVelKP = Double.NaN;
    double lastStepSettle = Double.NaN;

    // Adaptive FF state
    private double[] queuePowers;
    private int[] queueDirs; // bit 1 = +, bit 2 = - (3 = both)
    private int reps, qi, rep, dir, refineRound;
    private boolean adaptiveFf;
    private final TreeMap<Double, double[][]> ffData = new TreeMap<>(); // rounded power -> [2][reps]
    private final TreeMap<Double, boolean[]> ffTried = new TreeMap<>(); // rounded power -> {+ tried, - tried}
    private final List<Double> mid = new ArrayList<>(), dead = new ArrayList<>(), acc = new ArrayList<>();
    private final List<Double> taus = new ArrayList<>(), decs = new ArrayList<>();
    private final List<double[]> run = new ArrayList<>(); // this run: {t, speed in run direction}
    private double aEff, tdEff, vb0, ab0, a0, tCmd, tMove;
    private boolean slow;
    private final Map<Double, boolean[]> crawled = new TreeMap<>();        // power -> {+ crawled, - crawled}: never repeated
    private final TreeMap<Double, double[][][]> fric = new TreeMap<>();    // power -> [dir][bin]{sum, n}
    // breakaway ramp
    private int bkI;
    private double bkT, bkP, bkCapT, bkVSum, bkVMax;
    private int bkVN;
    private final List<Double> bkPos = new ArrayList<>(), bkNeg = new ArrayList<>(), bkVPos = new ArrayList<>(), bkVNeg = new ArrayList<>();
    private final List<String> bkLog = new ArrayList<>();

    // VEL state
    private double[] velCands;
    private double[] velSpeeds;
    private int velCi, velSi;
    private double[] velSq, velDpSum, velMaxOver;
    private int[] velN, velDpN, velRev;
    private int[][] velSegN;
    private boolean[] velBad;
    private double velPrevP;
    private boolean velHasPrevP;
    private final List<Double> coastRatios = new ArrayList<>();
    private double coastA0 = Double.NaN, coastV0 = 0.0;

    // POS / SHOOTER step state
    private double[] stepSeq = STEP_SEQ;
    private double[][] posCands;               // {decelDegS2, posKP}
    private int cand, k;
    private double stFrom, stRise, stOver;
    private double[][] res;                    // [cand] {sum settle, n settled, max overshoot, unsettled, sum rise, n rise}
    private boolean[] bad;

    // SHOOTER-ON measured trims (for parts 2 & 3 and suggestions)
    private double shScalePos = 1.0, shScaleNeg = 1.0;
    private double shBestDecel = Double.NaN, shBestPosKP = Double.NaN;

    // SHOOTER tracking sweep state
    private double vSq, vN, vOn, vRev;

    // SERVO check state (turret1 alone -> stop -> turret2 alone -> stop)
    private int sv1Dir, sv2Dir;
    private double svStartA, svPeakV, svVelSum;
    private int svVelN;
    private double sv1Delta, sv1Peak, sv1Mean, sv1Dur;
    private double sv2Delta, sv2Peak, sv2Mean, sv2Dur;

    public TurretTunarCore(Turret turret, Wheel wheel) {
        t = turret;
        this.wheel = wheel;
    }

    public State state() { return state; }
    public Stage stage() { return stage; }
    public boolean running() { return state == State.RUNNING; }
    public List<String> summary() { return summary; }
    public Map<String, Object> suggest() { return suggest; }
    public String csv() { return csv.toString(); }

    public void start(Stage s, double nowSec) {
        stage = s;
        state = State.RUNNING;
        now = nowSec;
        t.stop(); // clears any previous stall latch
        t.setTestParams(null);
        stageT0 = nowSec;
        summary.clear();
        suggest.clear();
        csv.setLength(0);
        rows = 0;
        loops = 0;
        loopSum = 0.0;
        maxLoopSec = 0.0;
        lastNow = Double.NaN;
        csv.append("t,loop_ms,volt,shooter_rpm,power,ff_power,fb_power,p_power,i_power,d_power,angle,vel,v_brake,v_raw,v_cmd,target,target_vel,turret_fv,brake_cut,holding,sh_on,mode,phase,ab_comp,ab_variant\n");
        stallT = -1;
        tgtVel = 0;
        qi = 0; rep = 0; dir = 1; cand = 0; k = 0; velCi = 0; velSi = 0; part = 0;
        shScalePos = 1.0; shScaleNeg = 1.0; shBestDecel = Double.NaN; shBestPosKP = Double.NaN;
        if (s == Stage.SERVO) servoInit();
        else if (s == Stage.FF) ffInit(FF_COARSE, FF_REPS, true);
        else if (s == Stage.VEL) velInit();
        else if (s == Stage.POS) stepInit(posGrid(), STEP_SEQ);
        else if (s == Stage.AB) abInit();
        else {
            part = 0;
            if (wheel != null) wheel.setRpm(shooterRpm);
            enter(90);
            moveToStart(0.0);
        }
    }

    /** Power 0 now, stage ends (B, OpMode stop, safety). */
    public void abort(String why) {
        if (state != State.RUNNING) return;
        t.stop();
        end();
        state = State.ABORTED;
        summary.add(0, "ABORTED: " + why);
        suggest.clear();
    }

    private void end() {
        t.setTestParams(null);
        if (stage == Stage.SHOOTER && wheel != null) wheel.setRpm(0.0);
    }

    private void finish() {
        end();
        holdAt(t.angleDeg());
        state = State.DONE;
        if (loops > 0) {
            summary.add(String.format(Locale.US, "loop mean %.1f ms, max %.1f ms (%d loops)",
                    1000.0 * loopSum / loops, 1000.0 * maxLoopSec, loops));
        }
    }

    public String stateLine() {
        switch (stage) {
            case SERVO: {
                String phName = phase == 1 ? String.format(Locale.US, "turret1 (%+.2f) ONLY", sv1Dir * SERVO_PWR)
                        : phase == 2 ? "STOP / pause before turret2"
                        : phase == 3 ? String.format(Locale.US, "turret2 (%+.2f) ONLY", sv2Dir * SERVO_PWR)
                        : phase == 4 ? "STOP / evaluating" : "init";
                return String.format(Locale.US, "SERVO %s ph %d: %s", state, phase, phName);
            }
            case FF:
                return String.format(Locale.US, "FF %s r%d ph %d (p %d/%d [tot %d], run %d/%d, dir %+d)",
                        state, refineRound, phase, qi + 1, queuePowers == null ? 0 : queuePowers.length,
                        ffData.size(), rep + 1, reps, dir);
            case VEL:
                return String.format(Locale.US, "VEL %s ph %d (cand %d/%d, spd %d/%d, dir %+d)",
                        state, phase, velCi + 1, velCands == null ? 0 : velCands.length, velSi + 1, velSpeeds == null ? 0 : velSpeeds.length, dir);
            case POS:
                return String.format(Locale.US, "POS %s ph %d (cand %d/%d, step %d/%d)",
                        state, phase, cand + 1, posCands == null ? 0 : posCands.length, k, stepSeq.length);
            case AB:
                return String.format(Locale.US, "AB %s comp %d/%d %s, run %d/%d (%s), move %d",
                        state, abComp + 1, AB_COMPS.length, AB_COMPS[Math.min(abComp, AB_COMPS.length - 1)].name,
                        abRun + 1, 2 * AB_REPS, abRun % 2 == 0 ? "A" : "B", AB_COMPS[Math.min(abComp, AB_COMPS.length - 1)].sweep ? abSeg + 1 : abMove + 1);
            default:
                return String.format(Locale.US, "SHOOTER %s part %d ph %d", state, part, phase);
        }
    }

    // ------------------------------------------------------------------ loop
    public void update(double nowSec) {
        update(nowSec, Double.NaN);
    }

    public void update(double nowSec, double batteryVolts) {
        now = nowSec;
        double dtLoop = Double.NaN;
        if (!Double.isNaN(lastNow)) {
            dtLoop = now - lastNow;
            loopSum += dtLoop;
            if (dtLoop > maxLoopSec) maxLoopSec = dtLoop;
            loops++;
        }
        lastNow = now;
        if (state != State.RUNNING) return;
        double a = t.angleDeg(), v = t.velocityDegPerSec(), p = t.power();
        if (rows++ < MAX_ROWS) {
            double shRpm = wheel != null ? wheel.rpm() : 0.0;
            csv.append(String.format(Locale.US, "%.4f,%.1f,%.2f,%.0f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.1f,%.1f,%.1f,%.1f,%.2f,%.1f,%.1f,%d,%d,%d,%d,%d,%d,%s\n",
                    now, Double.isNaN(dtLoop) ? 0.0 : 1000.0 * dtLoop,
                    Double.isNaN(batteryVolts) ? 0.0 : batteryVolts, shRpm,
                    p, t.ffPowerLast(), t.velFeedbackPower(), t.velPPower(), t.velIPower(), t.velDPower(), a, v,
                    t.vBrakeDegPerSec(), t.vRawDegPerSec(), t.commandedVelDegPerSec(),
                    Double.isNaN(tgt) ? a : tgt, tgtVel, t.targetVelDegPerSec(),
                    t.brakingCutLast() ? 1 : 0, t.isHolding() ? 1 : 0, t.shooterActive() ? 1 : 0,
                    t.mode().ordinal(), phase,
                    stage == Stage.AB ? abComp + 1 : 0, stage == Stage.AB && phase > 0 ? (abRun % 2 == 0 ? "A" : "B") : "-"));
        }
        if (Math.abs(a) > ABORT_DEG) {
            abort(String.format(Locale.US, "past +-%.0f deg (at %.1f)", ABORT_DEG, a));
            return;
        }
        if (stage != Stage.SERVO) {
            if (Math.abs(p) > STALL_P && Math.abs(v) < STALL_V) {
                if (stallT < 0) stallT = now;
                else if (now - stallT > STALL_SEC) {
                    abort(String.format(Locale.US, "stall: power %.2f, %.1f deg/s at %.1f deg", p, v, a));
                    return;
                }
            } else {
                stallT = -1;
            }
        }
        boolean candStage = stage == Stage.SERVO || stage == Stage.POS || stage == Stage.VEL || stage == Stage.AB || (stage == Stage.SHOOTER && part == 2);
        if (!candStage && now - stageT0 > 1.2 && t.isStalled()) {
            abort("turret stall guard cut");
            return;
        }
        switch (stage) {
            case SERVO: servoCheck(a, v); break;
            case FF: ff(a, v); break;
            case VEL: vel(a, v, p); break;
            case POS: step(a, v); break;
            case AB: ab(a, v); break;
            case SHOOTER:
                if (part == 0) {
                    if ((wheel == null || wheel.ready()) || now - phaseT0 > 4.0) {
                        summary.add(String.format(Locale.US, "shooter %.0f rpm (target %.0f)", wheel == null ? 0.0 : wheel.rpm(), shooterRpm));
                        part = 1;
                        ffInit(shooterPowers(), 2, false);
                    }
                } else if (part == 1) {
                    ff(a, v);
                } else if (part == 2) {
                    step(a, v);
                } else {
                    trackSweep(a, v);
                }
                break;
        }
    }

    private void enter(int ph) { phase = ph; phaseT0 = now; settleSince = -1; }

    // ------------------------------------------------------------------ Stage SERVO: single-servo health & direction check
    private void servoInit() {
        sv1Dir = 1; sv2Dir = 1;
        svStartA = 0.0; svPeakV = 0.0; svVelSum = 0.0; svVelN = 0;
        sv1Delta = sv1Peak = sv1Mean = sv1Dur = 0.0;
        sv2Delta = sv2Peak = sv2Mean = sv2Dur = 0.0;
        tgt = Double.NaN;
        enter(0);
    }

    private void servoCheck(double a, double v) {
        if (phase == 0) {
            sv1Dir = a > 30.0 ? -1 : 1;
            svStartA = a; svPeakV = 0.0; svVelSum = 0.0; svVelN = 0;
            t.setManualPower(sv1Dir * SERVO_PWR, Turret.ServoMask.SERVO1);
            enter(1);
        } else if (phase == 1) {
            t.setManualPower(sv1Dir * SERVO_PWR, Turret.ServoMask.SERVO1);
            if (Math.abs(v) > Math.abs(svPeakV)) svPeakV = v;
            if (now - phaseT0 >= 0.10) { svVelSum += v; svVelN++; }
            if (Math.abs(a - svStartA) >= SERVO_MAX_DEG || now - phaseT0 >= SERVO_RUN_SEC) {
                sv1Delta = a - svStartA;
                sv1Peak = svPeakV;
                sv1Mean = svVelN > 0 ? svVelSum / svVelN : v;
                sv1Dur = now - phaseT0;
                t.stop();
                enter(2);
            }
        } else if (phase == 2) {
            t.stop();
            if ((now - phaseT0 >= SERVO_PAUSE_SEC && Math.abs(v) < 3.0) || now - phaseT0 >= 1.5) {
                sv2Dir = a > 80.0 ? -1 : (a < -80.0 ? 1 : sv1Dir);
                svStartA = a; svPeakV = 0.0; svVelSum = 0.0; svVelN = 0;
                t.setManualPower(sv2Dir * SERVO_PWR, Turret.ServoMask.SERVO2);
                enter(3);
            }
        } else if (phase == 3) {
            t.setManualPower(sv2Dir * SERVO_PWR, Turret.ServoMask.SERVO2);
            if (Math.abs(v) > Math.abs(svPeakV)) svPeakV = v;
            if (now - phaseT0 >= 0.10) { svVelSum += v; svVelN++; }
            if (Math.abs(a - svStartA) >= SERVO_MAX_DEG || now - phaseT0 >= SERVO_RUN_SEC) {
                sv2Delta = a - svStartA;
                sv2Peak = svPeakV;
                sv2Mean = svVelN > 0 ? svVelSum / svVelN : v;
                sv2Dur = now - phaseT0;
                t.stop();
                enter(4);
            }
        } else {
            t.stop();
            if ((now - phaseT0 >= SERVO_SETTLE_SEC && Math.abs(v) < 3.0) || now - phaseT0 >= 1.0) {
                servoFinish();
            }
        }
    }

    private static String evalServo(int expectedDir, double delta, double peakV) {
        double dirMove = expectedDir * delta;
        double dirPeak = expectedDir * peakV;
        if (dirMove >= SERVO_MIN_MOVE_DEG && dirPeak >= SERVO_MIN_PEAK_VEL) return "OK";
        if (dirMove <= -SERVO_MIN_MOVE_DEG) return "WRONG_DIR";
        return "DEAD";
    }

    private void servoFinish() {
        String st1 = evalServo(sv1Dir, sv1Delta, sv1Peak);
        String st2 = evalServo(sv2Dir, sv2Delta, sv2Peak);
        summary.add(String.format(Locale.US, "turret1 (pwr %+.2f): %-9s  dAng %+5.1f deg, peak %+4.0f deg/s, mean %+4.0f deg/s (%.2f s)",
                sv1Dir * SERVO_PWR, st1, sv1Delta, sv1Peak, sv1Mean, sv1Dur));
        summary.add(String.format(Locale.US, "turret2 (pwr %+.2f): %-9s  dAng %+5.1f deg, peak %+4.0f deg/s, mean %+4.0f deg/s (%.2f s)",
                sv2Dir * SERVO_PWR, st2, sv2Delta, sv2Peak, sv2Mean, sv2Dur));
        if ("OK".equals(st1) && "OK".equals(st2)) {
            double v1 = Math.abs(sv1Peak), v2 = Math.abs(sv2Peak);
            double ratio = v1 > 1.0 ? v2 / v1 : Double.NaN;
            String warn = (!Double.isNaN(ratio) && (ratio < 0.55 || ratio > 1.80))
                    ? "  !! UNEVEN SPEEDS (check weaker servo/gear)" : "";
            summary.add(String.format(Locale.US, "speed ratio s2/s1 = %.2f%s", ratio, warn));
            summary.add(0, "SERVO CHECK PASS: both turret1 and turret2 work" + (warn.isEmpty() ? "" : " (uneven speed warning)"));
            finish();
        } else {
            if ("OK".equals(st1) && "WRONG_DIR".equals(st2)) summary.add("HINT: toggle Turret.servo2Reversed");
            else if ("WRONG_DIR".equals(st1) && "WRONG_DIR".equals(st2)) summary.add("HINT: toggle Turret.servosReversed (or Turret.encoderReversed)");
            abort("SERVO CHECK FAIL: turret1=" + st1 + ", turret2=" + st2);
        }
    }

    /** Copy of the active base params (including FF discovered earlier in this session, even before pressing A). */
    private Turret.TestParams baseParams() {
        Turret.TestParams tp = new Turret.TestParams();
        Turret.TestParams ff = lastFfParams;
        if (ff != null) {
            tp.maxPower = ff.maxPower;
            tp.maxVelDegS = ff.maxVelDegS;
            tp.satPower = ff.satPower;
            tp.accelDegS2 = ff.accelDegS2;
            tp.decelDegS2 = ff.decelDegS2;
            tp.deadTimeSec = ff.deadTimeSec;
            tp.kSPos = ff.kSPos;
            tp.kSNeg = ff.kSNeg;
            tp.ffModel = ff.ffModel;
            tp.ffSpeeds = ff.ffSpeeds;
            tp.ffSpeedsPos = ff.ffSpeedsPos;
            tp.ffSpeedsNeg = ff.ffSpeedsNeg;
            tp.ffPowersPos = ff.ffPowersPos;
            tp.ffPowersNeg = ff.ffPowersNeg;
            tp.ffMinVelPos = ff.ffMinVelPos;
            tp.ffSatVelPos = ff.ffSatVelPos;
            tp.ffRatKPos = ff.ffRatKPos;
            tp.ffMinVelNeg = ff.ffMinVelNeg;
            tp.ffSatVelNeg = ff.ffSatVelNeg;
            tp.ffRatKNeg = ff.ffRatKNeg;
            tp.smithDelaySec = ff.smithDelaySec;
            tp.smithTauAccSec = ff.smithTauAccSec;
        }
        if (!Double.isNaN(lastVelKP)) tp.velKP = lastVelKP;
        if (!Double.isNaN(lastCoastSec)) tp.coastSec = lastCoastSec;
        if (!Double.isNaN(lastSmithDelay)) tp.smithDelaySec = lastSmithDelay;
        if (!Double.isNaN(lastSmithTauAcc)) tp.smithTauAccSec = lastSmithTauAcc;
        if (!Double.isNaN(lastSmithTauBrake)) tp.smithTauBrakeSec = lastSmithTauBrake;
        if (!Double.isNaN(lastDecel)) tp.decelDegS2 = lastDecel;
        if (!Double.isNaN(lastPosKP)) tp.posKP = lastPosKP;
        return tp;
    }

    private void manual(double p) {
        Turret.TestParams tp = new Turret.TestParams();
        tp.maxPower = 1.0;
        t.setTestParams(tp);
        t.setManualPower(p);
        tgt = Double.NaN;
    }

    private void holdAt(double deg) {
        tgt = Math.max(-HOLD_MAX, Math.min(HOLD_MAX, deg));
        t.setTargetDeg(tgt);
    }

    /** Constant open-loop move to a stage start angle (smooth, zero PID/chatter while repositioning). */
    private void moveToStart(double deg) {
        tgt = Math.max(-HOLD_MAX, Math.min(HOLD_MAX, deg));
        t.setTestParams(null);
        double err = tgt - t.angleDeg();
        if (Math.abs(err) <= 12.0) t.stop();
        else t.setManualPower(Math.signum(err) * 0.16);
    }

    private boolean reached(double a, double v) {
        double err = tgt - a;
        if (Math.abs(err) <= 12.0) {
            if (t.power() != 0.0) t.stop();
            if (Math.abs(v) < 10.0) {
                if (settleSince < 0) settleSince = now;
            } else {
                settleSince = -1;
            }
        } else {
            settleSince = -1;
            double want = Math.signum(err) * 0.16;
            if (t.mode() != Turret.Mode.MANUAL || Math.signum(t.power()) != Math.signum(want)) t.setManualPower(want);
        }
        if (settleSince >= 0 && now - settleSince >= 0.25) return true;
        if (now - phaseT0 > 6.0) abort(String.format(Locale.US, "did not reach %.0f deg in 6 s (at %.1f)", tgt, a));
        return false;
    }

    // ------------------------------------------------------------------ 1. FF: adaptive binary-search + auto TABLE/RATIONAL LOOCV
    private void ffInit(double[] pw, int r, boolean adaptive) {
        queuePowers = pw.clone();
        queueDirs = new int[queuePowers.length];
        Arrays.fill(queueDirs, 3);
        reps = r;
        adaptiveFf = adaptive;
        refineRound = 0;
        qi = 0; rep = 0; dir = 1;
        ffData.clear();
        ffTried.clear();
        allocSlots(queuePowers);
        dead.clear(); acc.clear(); taus.clear(); decs.clear();
        crawled.clear();
        fric.clear();
        bkPos.clear(); bkNeg.clear(); bkVPos.clear(); bkVNeg.clear(); bkLog.clear();
        aEff = 600.0;
        tdEff = !Double.isNaN(lastDeadSec) ? Math.max(0.06, lastDeadSec) : Math.max(0.08, Turret.deadTimeSec);
        if (adaptive) {
            lastFfParams = null;
            lastFfActivePowers = null;
            lastSimcVelKP = Double.NaN;
            bkI = 0;
            enter(10);
            moveToStart(BK_RUNS[0][1]);
            return;
        }
        enter(0);
        moveToStart(-START);
    }

    private void allocSlots(double[] pw) {
        for (double p : pw) {
            double key = r3(p);
            if (!ffData.containsKey(key)) {
                double[][] arr = new double[2][Math.max(FF_REPS, reps)];
                Arrays.fill(arr[0], Double.NaN);
                Arrays.fill(arr[1], Double.NaN);
                ffData.put(key, arr);
            }
            if (!ffTried.containsKey(key)) {
                ffTried.put(key, new boolean[2]);
            }
        }
    }

    private void ff(double a, double v) {
        if (phase >= 10) { breakaway(a, v); return; }
        double p = r3(queuePowers[qi]), dv = dir * v, da = dir * a;
        switch (phase) {
            case 0:
                if (reached(a, v)) {
                    enter(1);
                    manual(dir * p);
                    mid.clear(); run.clear(); slow = false;
                    a0 = a; tCmd = -1; tMove = -1;
                }
                break;
            case 1: {
                if (tCmd < 0 && Math.abs(t.power()) > 0.05) tCmd = now;
                if (tCmd >= 0 && !Double.isNaN(a0) && Math.abs(a - a0) > 0.5) {
                    tMove = now;
                    if (p >= 0.25) {
                        double dtDead = now - tCmd;
                        dead.add(dtDead);
                        tdEff = Math.max(0.05, Math.min(0.18, avg(dead)));
                    }
                    a0 = Double.NaN;
                }
                double posDv = Math.max(0.0, dv);
                double margin = posDv * tdEff + 1.15 * posDv * posDv / (2.0 * aEff) + 12.0;
                boolean brake = da >= RUN_END - margin;
                if (now - phaseT0 > 1.0 && dv < CRAWL_V) { slow = true; brake = true; } // no crawling below 12 deg/s
                if (now - phaseT0 > 5.0) brake = true;
                if (!brake && Math.abs(a) <= FF_WIN) mid.add(dv);
                if (!brake && tMove >= 0) fricAdd(p, a, dv);
                if (run.size() < 2500) run.add(new double[]{now, dv});
                if (brake) {
                    double st = steady();
                    if (!Double.isNaN(st)) recordAccelAndTau(st, p);
                    double[][] slot = ffData.get(p);
                    if (slot != null && rep < slot[0].length) slot[dir > 0 ? 0 : 1][rep] = st;
                    boolean[] tr = ffTried.get(p);
                    if (tr != null) tr[dir > 0 ? 0 : 1] = true;
                    vb0 = Math.max(dv, 1.0); ab0 = a;
                    enter(2);
                    if (slow) { // crawl / sub-breakaway: just power 0 (a reverse brake here would be a stop-start pulse)
                        t.setTestParams(null);
                        t.stop();
                        tgt = Double.NaN;
                    } else {
                        manual(-dir * Math.min(Math.max(p * 0.5, 0.2), 0.5));
                    }
                }
                break;
            }
            case 2:
                if (dv < 30.0) {
                    double dist = dir * (a - ab0);
                    if (vb0 > 60.0 && dist > 1.0) {
                        double totalDec = vb0 * vb0 / (2.0 * dist);
                        aEff = Math.min(aEff * 1.5, Math.max(150.0, totalDec));
                        double distAfterTd = Math.max(2.0, dist - vb0 * tdEff);
                        double dvEnd = Math.max(0.0, dv);
                        double aBrake = clip((vb0 * vb0 - dvEnd * dvEnd) / (2.0 * distAfterTd), 150.0, 1800.0);
                        decs.add(aBrake);
                    }
                    t.setTestParams(null);
                    holdAt(a);
                    double[][] slot = ffData.get(p);
                    double st = slot != null ? slot[dir > 0 ? 0 : 1][rep] : Double.NaN;
                    boolean noSteady = Double.isNaN(st) && !slow;
                    if (slow && Double.isNaN(st)) { // never reached a steady speed (sub-breakaway / crawl): not repeated
                        boolean[] cr = crawled.get(p);
                        if (cr == null) { cr = new boolean[2]; crawled.put(p, cr); }
                        cr[dir > 0 ? 0 : 1] = true;
                    }
                    nextFfRun();
                    while (qi < queuePowers.length && !wantFfRun(qi, dir)) nextFfRun();
                    if (noSteady) {
                        summary.add(String.format(Locale.US, "p %.3f: no steady window before brake point, stopping climb", p));
                        qi = queuePowers.length;
                    }
                    if (qi >= queuePowers.length) {
                        if (adaptiveFf && startRefineRound()) return;
                        ffResult();
                        afterFf();
                        return;
                    }
                    enter(0);
                    moveToStart(-dir * START);
                } else if (now - phaseT0 > 2.0) {
                    abort("brake took over 2 s");
                }
                break;
        }
    }

    private void nextFfRun() {
        if (dir > 0) {
            dir = -1;
        } else {
            dir = 1;
            if (++rep >= reps) {
                rep = 0;
                qi++;
            }
        }
    }

    private boolean wantFfRun(int idx, int d) {
        if (idx < 0 || idx >= queuePowers.length) return false;
        int bit = d > 0 ? 1 : 2;
        if (queueDirs != null && idx < queueDirs.length && (queueDirs[idx] & bit) == 0) return false;
        return !isCrawled(r3(queuePowers[idx]), d);
    }

    private boolean isCrawled(double p, int d) {
        boolean[] cr = crawled.get(p);
        return cr != null && cr[d > 0 ? 0 : 1];
    }

    private void fricAdd(double p, double a, double dv) {
        for (int b = 0; b < FRIC_BINS.length; b++) {
            if (Math.abs(a - FRIC_BINS[b]) <= FRIC_HALF) {
                double[][][] f = fric.get(p);
                if (f == null) { f = new double[2][FRIC_BINS.length][2]; fric.put(p, f); }
                double[] c = f[dir > 0 ? 0 : 1][b];
                c[0] += dv;
                c[1]++;
            }
        }
    }

    /**
     * Breakaway ramp (phases 10 move, 11 ramp, 13 hold, 12 coast): one slow continuous ramp 0 -> BK_CAP at BK_RATE per s
     * per run; at the first sustained motion (> BK_MOVE_V for BK_SUSTAIN s) the power is kept as it is for BK_HOLD s
     * (speed right after breakaway = slowest continuous speed; stick-slip shows here), then power 0. BK_CAP held 0.5 s
     * without motion = no breakaway. No pulsing, no reverse.
     */
    private void breakaway(double a, double v) {
        double d = BK_RUNS[bkI][0], a0b = BK_RUNS[bkI][1];
        switch (phase) {
            case 10:
                if (reached(a, v)) {
                    enter(11);
                    bkT = -1; bkCapT = -1;
                    manual(0.0);
                }
                break;
            case 11: {
                double pw = Math.min(BK_CAP, BK_RATE * (now - phaseT0));
                manual(d * pw);
                boolean done = false;
                if (d * v > BK_MOVE_V) {
                    if (bkT < 0) { bkT = now; bkP = pw; }
                    else if (now - bkT >= BK_SUSTAIN) {
                        double br = r3(Math.max(0.0, bkP - BK_RATE * tdEff)); // the ramp kept rising during the dead time
                        (d > 0 ? bkPos : bkNeg).add(br);
                        bkP = pw; // hold exactly this power
                        bkVSum = 0; bkVN = 0; bkVMax = 0;
                        enter(13);
                        return;
                    }
                } else {
                    bkT = -1;
                }
                if (!done && pw >= BK_CAP) {
                    if (bkCapT < 0) bkCapT = now;
                    else if (now - bkCapT >= 0.5) {
                        bkLog.add(String.format(Locale.US, "breakaway %s at %.0f deg: none up to %.2f", d > 0 ? "+" : "-", a0b, BK_CAP));
                        done = true;
                    }
                }
                if (done || Math.abs(a - a0b) > BK_MAX_TRAVEL) {
                    t.setTestParams(null);
                    t.stop();
                    tgt = Double.NaN;
                    enter(12);
                }
                break;
            }
            case 13: { // constant power right after breakaway
                manual(d * bkP);
                double el = now - phaseT0;
                if (el >= 0.5 * BK_HOLD) { bkVSum += d * v; bkVN++; }
                bkVMax = Math.max(bkVMax, d * v);
                if (el >= BK_HOLD || Math.abs(a - a0b) > BK_MAX_TRAVEL) {
                    double vAfter = bkVN > 0 ? bkVSum / bkVN : Double.NaN;
                    List<Double> bl = d > 0 ? bkPos : bkNeg;
                    if (!Double.isNaN(vAfter)) (d > 0 ? bkVPos : bkVNeg).add(vAfter);
                    bkLog.add(String.format(Locale.US, "breakaway %s at %+.0f deg: %.3f (ramp power %.3f), speed right after %.0f deg/s (max %.0f)",
                            d > 0 ? "+" : "-", a0b, bl.get(bl.size() - 1), bkP, vAfter, bkVMax));
                    t.setTestParams(null);
                    t.stop();
                    tgt = Double.NaN;
                    enter(12);
                }
                break;
            }
            case 12:
                if (Math.abs(v) < 5.0 || now - phaseT0 > 1.5) {
                    if (++bkI < BK_RUNS.length) {
                        enter(10);
                        moveToStart(BK_RUNS[bkI][1]);
                    } else {
                        qi = 0; rep = 0; dir = 1;
                        enter(0);
                        moveToStart(-START);
                    }
                }
                break;
        }
    }

    /**
     * Per-direction derivative-driven binary search around breakaway cliffs, steep |dv/dp| slopes, and curvature knees.
     * Zooms independently for + and - directions all the way down to 0.001 (~0.9 us PWM) resolution.
     */
    private boolean startRefineRound() {
        if (refineRound >= MAX_REFINE_ROUNDS) return false;
        int budget = MAX_FF_POWERS - ffData.size();
        if (budget <= 0) return false;

        // Per midpoint -> {score, dirMask (1=+, 2=-, 3=both)}
        TreeMap<Double, double[]> candMap = new TreeMap<>();
        TreeMap<Double, String> candWhy = new TreeMap<>();

        for (int d = 0; d < 2; d++) {
            int bit = d == 0 ? 1 : 2;
            String dTag = d == 0 ? "+" : "-";
            // Collect all powers actually tried in this direction (sorted ascending)
            List<Double> ps = new ArrayList<>();
            List<Double> vs = new ArrayList<>();
            for (Map.Entry<Double, double[][]> e : ffData.entrySet()) {
                double p = e.getKey();
                boolean[] tr = ffTried.get(p);
                double v = meanDir(e.getValue())[d];
                if (!Double.isNaN(v) || (tr != null && tr[d])) {
                    ps.add(p);
                    vs.add(v); // NaN = tried and sub-breakaway / crawled
                }
            }
            int n = ps.size();
            for (int i = 0; i < n - 1; i++) {
                double p0 = ps.get(i), p1 = ps.get(i + 1), gap = p1 - p0;
                if (gap < MIN_POWER_GAP - 1e-6) continue;
                double midP = r3(0.5 * (p0 + p1));
                if (midP <= p0 + 1e-6 || midP >= p1 - 1e-6) continue;
                boolean[] trMid = ffTried.get(midP);
                if (trMid != null && trMid[d]) continue;

                double v0 = vs.get(i), v1 = vs.get(i + 1);
                double score = 0.0;
                String why = "";
                if (Double.isNaN(v0) && !Double.isNaN(v1)) {
                    // Breakaway cliff binary search (highest priority until 0.001 resolution!)
                    score = 500.0 + v1 + 200.0 * gap;
                    why = String.format(Locale.US, "%scliff(%.0f)", dTag, v1);
                } else if (!Double.isNaN(v0) && !Double.isNaN(v1)) {
                    double dv = Math.abs(v1 - v0);
                    double slope = dv / gap; // |dv/dp| derivative
                    if (dv < 5.0 && v0 > 80.0) continue; // flat saturated tail
                    if (dv >= JUMP_REFINE_DPS || (slope >= SLOPE_REFINE && dv >= 6.0)) {
                        score = dv + 0.015 * slope;
                        why = String.format(Locale.US, "%sdv=%.0f,s=%.0f", dTag, dv, slope);
                    } else {
                        // Curvature: second derivative (slope ratio vs neighbor segments)
                        double ratio = 1.0;
                        if (i > 0 && !Double.isNaN(vs.get(i - 1))) {
                            double sPrev = Math.abs(v0 - vs.get(i - 1)) / Math.max(1e-4, p0 - ps.get(i - 1));
                            if (sPrev > 10.0 && slope > 10.0) ratio = Math.max(ratio, Math.max(sPrev / slope, slope / sPrev));
                        }
                        if (i + 2 < n && !Double.isNaN(vs.get(i + 2))) {
                            double sNext = Math.abs(vs.get(i + 2) - v1) / Math.max(1e-4, ps.get(i + 2) - p1);
                            if (sNext > 10.0 && slope > 10.0) ratio = Math.max(ratio, Math.max(sNext / slope, slope / sNext));
                        }
                        if (ratio > 1.5 && dv >= 8.0) {
                            score = 15.0 * ratio;
                            why = String.format(Locale.US, "%scurv=%.1fx", dTag, ratio);
                        }
                    }
                }
                if (score > 0.0) {
                    double[] prev = candMap.get(midP);
                    if (prev == null) {
                        candMap.put(midP, new double[]{score, bit});
                        candWhy.put(midP, why);
                    } else {
                        prev[0] = Math.max(prev[0], score) + 25.0; // bonus if both directions want this midpoint
                        prev[1] = (int) prev[1] | bit;
                        candWhy.put(midP, candWhy.get(midP) + "/" + why);
                    }
                }
            }
        }
        if (candMap.isEmpty()) return false;

        List<double[]> cands = new ArrayList<>(); // {midP, score, mask}
        for (Map.Entry<Double, double[]> e : candMap.entrySet()) {
            cands.add(new double[]{e.getKey(), e.getValue()[0], e.getValue()[1]});
        }
        Collections.sort(cands, (x, y) -> Double.compare(y[1], x[1]));
        int take = Math.min(budget, Math.min(4, cands.size()));
        List<double[]> picked = new ArrayList<>(cands.subList(0, take));
        Collections.sort(picked, (x, y) -> Double.compare(x[0], y[0]));

        double[] next = new double[take];
        int[] nextDirs = new int[take];
        StringBuilder desc = new StringBuilder();
        for (int i = 0; i < take; i++) {
            next[i] = picked.get(i)[0];
            nextDirs[i] = (int) picked.get(i)[2];
            if (i > 0) desc.append(", ");
            desc.append(String.format(Locale.US, "%.3f[%s]", next[i], candWhy.get(next[i])));
        }

        refineRound++;
        reps = 1; // 1 rep for fine refinement points keeps full 6-round 0.001 binary search fast (~2.5 min total)
        queuePowers = next;
        queueDirs = nextDirs;
        qi = 0; rep = 0; dir = 1;
        allocSlots(queuePowers);
        while (qi < queuePowers.length && !wantFfRun(qi, dir)) nextFfRun();
        if (qi >= queuePowers.length) return false;
        summary.add(String.format(Locale.US, "FF refine r%d: %s", refineRound, desc));
        enter(0);
        moveToStart(-dir * START);
        return true;
    }

    private static double[] meanDir(double[][] slot) {
        double[] out = {Double.NaN, Double.NaN};
        if (slot == null) return out;
        for (int d = 0; d < 2; d++) {
            double s = 0; int c = 0;
            for (double x : slot[d]) if (!Double.isNaN(x)) { s += x; c++; }
            if (c > 0) out[d] = s / c;
        }
        return out;
    }

    /** Mean across the full symmetric |angle| <= FF_WIN window (already 90 deg past start = steady); NaN if too few / < 40 deg/s. */
    private double steady() {
        int n = mid.size();
        if (n < 6) return Double.NaN;
        double s = 0;
        for (int j = 0; j < n; j++) s += mid.get(j);
        s /= n;
        return s < CRAWL_V ? Double.NaN : s;
    }

    /** Record 0->90% ramp acceleration and FOPDT tau (time from first motion to 63.2% of steady speed). */
    private void recordAccelAndTau(double st, double p) {
        if (tCmd < 0) return;
        boolean got63 = false, got90 = false;
        for (double[] x : run) {
            if (!got63 && p >= 0.25 && tMove >= 0 && x[1] >= 0.632 * st) {
                double tau = x[0] - tMove;
                if (tau >= 0.015 && tau <= 0.6) taus.add(tau);
                got63 = true;
            }
            if (!got90 && x[1] >= 0.9 * st) {
                acc.add(0.9 * st / Math.max(0.02, x[0] - tCmd));
                got90 = true;
            }
            if (got63 && got90) break;
        }
    }

    // ---- Shifted Rational saturation model fit in VELOCITY domain: v(p) = v0 + (Vsat - v0) * dp / (dp + k), dp = p - kS
    // Handles both smooth (v0 = 0) and step-like CR servos (v0 > 0) accurately down to the breakaway cliff.
    static final class RatFit {
        final double ks, v0, k, vsat, velRms;
        final boolean ok;
        RatFit(double ks, double v0, double k, double vsat, double velRms, boolean ok) {
            this.ks = ks; this.v0 = v0; this.k = k; this.vsat = vsat; this.velRms = velRms; this.ok = ok;
        }
        double evalVel(double p) {
            double dp = p - ks;
            return dp <= 0.0 ? 0.0 : v0 + (vsat - v0) * dp / (dp + k);
        }
    }

    /** Velocity-domain least-squares fit of classic unshifted v(p) = Vsat * (p - kS) / ((p - kS) + k) (v0 = 0, no dead-zone clamp). */
    static RatFit fitShiftedRational(double[] p, double[] v, double ks) {
        int n = Math.min(p.length, v.length);
        if (n < 3 || Double.isNaN(ks)) return new RatFit(0, 0, 0, 0, Double.NaN, false);
        double vMax = 0.0;
        int valid = 0;
        for (int j = 0; j < n; j++) {
            if (p[j] > ks + 1e-4) {
                vMax = Math.max(vMax, v[j]);
                valid++;
            }
        }
        if (valid < 3 || vMax < 10.0) return new RatFit(0, 0, 0, 0, Double.NaN, false);
        double bestRms = 1e9, bestVsat = 0, bestK = 0;
        for (int pass = 0; pass < 2; pass++) {
            double kLo = pass == 0 ? 0.002 : Math.max(0.001, bestK * 0.5);
            double kHi = pass == 0 ? 0.500 : Math.min(1.0, bestK * 2.0);
            int steps = pass == 0 ? 80 : 40;
            for (int it = 0; it <= steps; it++) {
                double k = pass == 0 ? kLo * Math.pow(kHi / kLo, (double) it / steps) : kLo + (kHi - kLo) * it / steps;
                double s11 = 0, b1 = 0;
                for (int j = 0; j < n; j++) {
                    double dp = p[j] - ks;
                    if (dp <= 1e-4) continue;
                    double g = dp / (dp + k);
                    s11 += g * g;
                    b1 += g * v[j];
                }
                if (s11 < 1e-12) continue;
                double vsat = b1 / s11;
                if (vsat <= 1.012 * vMax || vsat > 4.0 * vMax) continue;
                double sq = 0;
                for (int j = 0; j < n; j++) {
                    double dp = p[j] - ks;
                    if (dp <= 1e-4) continue;
                    double vp = vsat * dp / (dp + k);
                    double e = vp - v[j];
                    sq += e * e;
                }
                double rms = Math.sqrt(sq / valid);
                if (rms < bestRms) { bestRms = rms; bestVsat = vsat; bestK = k; }
            }
            if (bestRms >= 1e8) break;
        }
        boolean ok = bestRms < 1e8 && bestVsat > 1.012 * vMax && bestK > 1e-4;
        return new RatFit(ks, 0.0, bestK, bestVsat, ok ? bestRms : Double.NaN, ok);
    }

    /** Velocity-domain Leave-One-Out Cross-Validation RMS (deg/s) comparing per-direction TABLE vs Shifted RATIONAL. */
    static double[] evalLoocvVel(double[] pPos, double[] vPos, double ksPos, double[] pNeg, double[] vNeg, double ksNeg) {
        double lutSq = 0, ratSq = 0;
        int lutN = 0, ratN = 0;
        for (int d = 0; d < 2; d++) {
            double[] p = d == 0 ? pPos : pNeg;
            double[] v = d == 0 ? vPos : vNeg;
            double ks = d == 0 ? ksPos : ksNeg;
            int m = p.length;
            if (m < 4) continue;
            for (int hold = 1; hold < m - 1; hold++) {
                double[] pSub = new double[m - 1], vSub = new double[m - 1];
                for (int j = 0, q = 0; j < m; j++) if (j != hold) { pSub[q] = p[j]; vSub[q] = v[j]; q++; }
                double predLut = inv(pSub, vSub, p[hold]);
                double eLut = predLut - v[hold];
                lutSq += eLut * eLut;
                lutN++;
                RatFit rf = fitShiftedRational(pSub, vSub, ks);
                if (rf.ok) {
                    double eRat = rf.evalVel(p[hold]) - v[hold];
                    ratSq += eRat * eRat;
                    ratN++;
                }
            }
        }
        double lutRms = lutN > 0 ? Math.sqrt(lutSq / lutN) : Double.NaN;
        double ratRms = ratN == lutN && ratN > 0 ? Math.sqrt(ratSq / ratN) : Double.NaN;
        return new double[]{lutRms, ratRms};
    }

    private void ffResult() {
        List<double[]> okBoth = new ArrayList<>(); // for SHOOTER scale & fricSummary
        List<double[]> okPos = new ArrayList<>();  // independent + direction {p, v}
        List<double[]> okNeg = new ArrayList<>();  // independent - direction {p, v}
        double lpBoth = 0, lnBoth = 0;
        double lpPos = 0, lpNeg = 0;
        double vTopPos = Double.NaN, vTopNeg = Double.NaN;
        for (double[][] slot : ffData.values()) {
            double[] md = meanDir(slot);
            if (!Double.isNaN(md[0]) && !(md[0] <= vTopPos)) vTopPos = md[0];
            if (!Double.isNaN(md[1]) && !(md[1] <= vTopNeg)) vTopNeg = md[1];
        }
        double satP = Double.NaN;
        for (Map.Entry<Double, double[][]> e : ffData.entrySet()) {
            double[] md = meanDir(e.getValue());
            if (!Double.isNaN(md[0]) && !Double.isNaN(md[1]) && md[0] >= 0.95 * vTopPos && md[1] >= 0.95 * vTopNeg) {
                satP = e.getKey();
                break;
            }
        }
        double prevPPos = Double.NaN, prevVPos = Double.NaN, prevPNeg = Double.NaN, prevVNeg = Double.NaN;
        for (Map.Entry<Double, double[][]> e : ffData.entrySet()) {
            double p = e.getKey();
            double[][] slot = e.getValue();
            double[] m = new double[]{Double.NaN, Double.NaN};
            for (int d = 0; d < 2; d++) {
                double s = 0, lo = 1e9, hi = -1e9; int c = 0;
                for (double x : slot[d]) if (!Double.isNaN(x)) { s += x; c++; lo = Math.min(lo, x); hi = Math.max(hi, x); }
                m[d] = c > 0 ? s / c : Double.NaN;
                if (c > 0) {
                    double pwmUs = 1500.0 + (d == 0 ? 900.0 : -900.0) * p;
                    double prevP = d == 0 ? prevPPos : prevPNeg, prevV = d == 0 ? prevVPos : prevVNeg;
                    String slopeStr = !Double.isNaN(prevP) && p > prevP + 1e-6
                            ? String.format(Locale.US, "  dv/dp %+.0f", (m[d] - prevV) / (p - prevP)) : "";
                    summary.add(String.format(Locale.US, "p %.3f %s (%.0f us): %.0f deg/s (spread %.0f, %d runs)%s",
                            p, d == 0 ? "+" : "-", pwmUs, m[d], hi - lo, c, slopeStr));
                    if (d == 0) { prevPPos = p; prevVPos = m[d]; } else { prevPNeg = p; prevVNeg = m[d]; }
                }
            }
            // Keep ALL monotonic points independently per direction (never drop + low-speed points because - is NaN!)
            if (!Double.isNaN(m[0]) && (okPos.isEmpty() || m[0] > lpPos + 0.5)) {
                okPos.add(new double[]{p, m[0]});
                lpPos = m[0];
            }
            if (!Double.isNaN(m[1]) && (okNeg.isEmpty() || m[1] > lpNeg + 0.5)) {
                okNeg.add(new double[]{p, m[1]});
                lpNeg = m[1];
            }
            if (!Double.isNaN(m[0]) && !Double.isNaN(m[1]) && m[0] > SAT_GROWTH * lpBoth && m[1] > SAT_GROWTH * lnBoth) {
                okBoth.add(new double[]{p, m[0], m[1]});
                lpBoth = m[0]; lnBoth = m[1];
            }
        }
        double meanLoop = loops > 0 ? loopSum / loops : 0.02;
        double dmRaw = avg(dead);
        double dm = Double.isNaN(dmRaw) ? Double.NaN : Math.max(0.02, dmRaw - 0.5 * meanLoop);
        double am = avg(acc), decm = avg(decs), taum = avg(taus);
        String tail = String.format(Locale.US, "; accel %.0f, decel %.0f deg/s^2; td %.0f ms, tau %.0f ms",
                am, decm, 1000.0 * dm, 1000.0 * taum);

        if (stage == Stage.SHOOTER) {
            computeShooterFfScale(okBoth, tail);
            return;
        }

        if (!Double.isNaN(dm)) lastDeadSec = dm;
        if (okPos.size() < 2 || okNeg.size() < 2) {
            summary.add(0, "FF: under 2 good powers per direction, nothing suggested" + tail);
            return;
        }
        int nP = okPos.size(), nN = okNeg.size();
        double[] actPPos = new double[nP], actVPos = new double[nP];
        for (int j = 0; j < nP; j++) { actPPos[j] = okPos.get(j)[0]; actVPos[j] = okPos.get(j)[1]; }
        double[] actPNeg = new double[nN], actVNeg = new double[nN];
        for (int j = 0; j < nN; j++) { actPNeg[j] = okNeg.get(j)[0]; actVNeg[j] = okNeg.get(j)[1]; }
        int mBoth = okBoth.size();
        double[] pwBoth = new double[mBoth], sPosBoth = new double[mBoth], sNegBoth = new double[mBoth];
        for (int j = 0; j < mBoth; j++) { pwBoth[j] = okBoth.get(j)[0]; sPosBoth[j] = okBoth.get(j)[1]; sNegBoth[j] = okBoth.get(j)[2]; }
        lastFfActivePowers = mBoth >= 2 ? pwBoth.clone() : actPPos.clone();

        // 0. kS per direction = MEASURED breakaway ramp (keeps kS safely above standstill stick-slip; never dragged down
        //    below breakaway by sub-breakaway coasting sweep points like +0.049)
        double bkP = avg(bkPos), bkN = avg(bkNeg);
        double[] lowMove = lowestMoving(); // {power +, speed +, power -, speed -}
        double measP = !Double.isNaN(bkP) ? bkP : (Double.isNaN(lowMove[0]) ? Double.NaN : Math.max(0.01, lowMove[0] - 0.001));
        double measN = !Double.isNaN(bkN) ? bkN : (Double.isNaN(lowMove[2]) ? Double.NaN : Math.max(0.01, lowMove[2] - 0.001));
        double ksP = r3(Double.isNaN(measP) ? Math.max(0.01, actPPos[0] - 0.002) : measP);
        double ksN = r3(Double.isNaN(measN) ? Math.max(0.01, actPNeg[0] - 0.002) : measN);

        // 1. Per-Direction Lookup Tables (TABLE): measured points strictly above kS so low-speed interpolation stays above stick-slip
        List<double[]> tblPos = new ArrayList<>(), tblNeg = new ArrayList<>();
        for (int j = 0; j < nP; j++) if (actPPos[j] > ksP + 1e-4) tblPos.add(new double[]{actPPos[j], actVPos[j]});
        for (int j = 0; j < nN; j++) if (actPNeg[j] > ksN + 1e-4) tblNeg.add(new double[]{actPNeg[j], actVNeg[j]});
        if (tblPos.size() < 2) { tblPos.clear(); for (int j = 0; j < nP; j++) tblPos.add(new double[]{actPPos[j], actVPos[j]}); }
        if (tblNeg.size() < 2) { tblNeg.clear(); for (int j = 0; j < nN; j++) tblNeg.add(new double[]{actPNeg[j], actVNeg[j]}); }
        double[] fitPPos = new double[tblPos.size()], fitVPos = new double[tblPos.size()];
        for (int j = 0; j < tblPos.size(); j++) { fitPPos[j] = tblPos.get(j)[0]; fitVPos[j] = tblPos.get(j)[1]; }
        double[] fitPNeg = new double[tblNeg.size()], fitVNeg = new double[tblNeg.size()];
        for (int j = 0; j < tblNeg.size(); j++) { fitPNeg[j] = tblNeg.get(j)[0]; fitVNeg[j] = tblNeg.get(j)[1]; }

        double[] spPos = new double[fitPPos.length + 1], ppPos = new double[fitPPos.length + 1];
        spPos[0] = 0.0; ppPos[0] = ksP;
        for (int j = 0; j < fitPPos.length; j++) {
            spPos[j + 1] = r1(fitVPos[j]);
            ppPos[j + 1] = r3(Math.max(fitPPos[j], ppPos[j] + 0.001));
        }
        double[] spNeg = new double[fitPNeg.length + 1], ppNeg = new double[fitPNeg.length + 1];
        spNeg[0] = 0.0; ppNeg[0] = ksN;
        for (int j = 0; j < fitPNeg.length; j++) {
            spNeg[j + 1] = r1(fitVNeg[j]);
            ppNeg[j + 1] = r3(Math.max(fitPNeg[j], ppNeg[j] + 0.001));
        }

        // 2. Classic Unshifted Rational Fit (v0 = 0, no dead-zone clamp) + Velocity-Domain LOOCV auto-selection
        RatFit ratPos = fitShiftedRational(fitPPos, fitVPos, ksP);
        RatFit ratNeg = fitShiftedRational(fitPNeg, fitVNeg, ksN);
        double[] loocv = evalLoocvVel(fitPPos, fitVPos, ksP, fitPNeg, fitVNeg, ksN);
        boolean chooseRational = fitPPos.length >= 4 && fitPNeg.length >= 4 && ratPos.ok && ratNeg.ok
                && !Double.isNaN(loocv[1]) && !Double.isNaN(loocv[0])
                && loocv[1] <= loocv[0] * 1.15;
        Turret.FfModel winner = chooseRational ? Turret.FfModel.RATIONAL : Turret.FfModel.TABLE;

        // 3. Top speed, accel, decel, dead time, FOPDT (K, tau, td) -> SIMC velKP seed
        double topSpd = Math.min(vTopPos, vTopNeg);
        double sugMaxVel = Math.floor(Math.max(60.0, 0.92 * topSpd));
        double sugSat = Double.isNaN(satP) ? Double.NaN : r3(clip(satP, 0.1, 1.0));
        double sugAccel = Double.isNaN(am) ? Double.NaN : round10(clip(0.85 * am, 200.0, 1500.0));
        double sugDecel = Double.isNaN(decm) ? Double.NaN : round10(clip(0.85 * decm, 150.0, 1500.0));
        double sugTd = Double.isNaN(dm) ? Double.NaN : r3(clip(dm, 0.02, 0.20));
        if (!Double.isNaN(sugDecel)) lastDecel = sugDecel;

        double sLo = 0.5 * (actVPos[0] + actVNeg[0]);
        double sHi = 0.5 * (actVPos[nP - 1] + actVNeg[nN - 1]);
        double pSpan = Math.max(0.05, 0.5 * ((actPPos[nP - 1] - actPPos[0]) + (actPNeg[nN - 1] - actPNeg[0])));
        double kPlant = Math.max(50.0, (sHi - sLo) / pSpan);
        double tauUse = Double.isNaN(taum) ? 0.035 : clip(taum, 0.015, 0.50);
        double tdUse = Double.isNaN(sugTd) ? Math.max(0.03, Turret.deadTimeSec) : sugTd;
        double sugSmithL = r3(clip(tdUse - 0.020, 0.030, 0.120));
        double sugSmithTauA = r3(clip(tauUse, 0.015, 0.120));
        lastSmithDelay = sugSmithL;
        lastSmithTauAcc = sugSmithTauA;
        double simcVelKP = r5(clip(tauUse / (kPlant * (1.5 * tdUse + tdUse)), 0.0001, 0.005));
        lastSimcVelKP = simcVelKP;

        // Save in-session params so VEL / POS / SHOOTER immediately use the winning FF model!
        Turret.TestParams fp = new Turret.TestParams();
        fp.maxPower = 1.0;
        fp.maxVelDegS = sugMaxVel;
        if (!Double.isNaN(sugSat)) fp.satPower = sugSat;
        if (!Double.isNaN(sugAccel)) fp.accelDegS2 = sugAccel;
        if (!Double.isNaN(sugDecel)) fp.decelDegS2 = sugDecel;
        if (!Double.isNaN(sugTd)) fp.deadTimeSec = sugTd;
        fp.smithDelaySec = sugSmithL;
        fp.smithTauAccSec = sugSmithTauA;
        fp.kSPos = ksP;
        fp.kSNeg = ksN;
        fp.ffModel = winner;
        fp.ffSpeedsPos = spPos;
        fp.ffPowersPos = ppPos;
        fp.ffSpeedsNeg = spNeg;
        fp.ffPowersNeg = ppNeg;
        if (ratPos.ok && ratNeg.ok) {
            fp.ffMinVelPos = r1(ratPos.v0);
            fp.ffSatVelPos = r1(ratPos.vsat);
            fp.ffRatKPos = r4(ratPos.k);
            fp.ffMinVelNeg = r1(ratNeg.v0);
            fp.ffSatVelNeg = r1(ratNeg.vsat);
            fp.ffRatKNeg = r4(ratNeg.k);
        }
        lastFfParams = fp;

        suggest.put("SimpleTurret.maxPower", 1.0);
        suggest.put("SimpleTurret.ffModel", winner);
        suggest.put("SimpleTurret.ffSpeedsPos", spPos);
        suggest.put("SimpleTurret.ffPowersPos", ppPos);
        suggest.put("SimpleTurret.ffSpeedsNeg", spNeg);
        suggest.put("SimpleTurret.ffPowersNeg", ppNeg);
        if (ratPos.ok && ratNeg.ok) {
            suggest.put("SimpleTurret.ffMinVelPos", r1(ratPos.v0));
            suggest.put("SimpleTurret.ffSatVelPos", r1(ratPos.vsat));
            suggest.put("SimpleTurret.ffRatKPos", r4(ratPos.k));
            suggest.put("SimpleTurret.ffMinVelNeg", r1(ratNeg.v0));
            suggest.put("SimpleTurret.ffSatVelNeg", r1(ratNeg.vsat));
            suggest.put("SimpleTurret.ffRatKNeg", r4(ratNeg.k));
        }
        suggest.put("SimpleTurret.kSPos", ksP);
        suggest.put("SimpleTurret.kSNeg", ksN);
        suggest.put("SimpleTurret.maxVelDegS", sugMaxVel);
        if (!Double.isNaN(sugSat)) suggest.put("SimpleTurret.satPower", sugSat);
        if (!Double.isNaN(sugAccel)) suggest.put("SimpleTurret.accelDegS2", sugAccel);
        if (!Double.isNaN(sugDecel)) suggest.put("SimpleTurret.decelDegS2", sugDecel);
        if (!Double.isNaN(sugTd)) suggest.put("SimpleTurret.deadTimeSec", sugTd);
        suggest.put("SimpleTurret.smithDelaySec", sugSmithL);
        suggest.put("SimpleTurret.smithTauAccSec", sugSmithTauA);

        summary.add(String.format(Locale.US, "FF model: %s (velocity LOOCV RMS: TABLE %.1f deg/s vs Shifted RATIONAL %.1f deg/s; +%d / -%d active pts from %d powers)",
                winner.name(), loocv[0], loocv[1], nP, nN, ffData.size()));
        if (ratPos.ok && ratNeg.ok) {
            summary.add(String.format(Locale.US, "  Shifted RATIONAL: + v0 %.0f Vsat %.1f k %.4f kS %.3f (rms %.1f deg/s) | - v0 %.0f Vsat %.1f k %.4f kS %.3f (rms %.1f deg/s)",
                    ratPos.v0, ratPos.vsat, ratPos.k, ratPos.ks, ratPos.velRms,
                    ratNeg.v0, ratNeg.vsat, ratNeg.k, ratNeg.ks, ratNeg.velRms));
        }
        summary.add(String.format(Locale.US, "FOPDT: K %.0f (deg/s)/pwr, tau %.0f ms, td %.0f ms -> SIMC velKP %.5f",
                kPlant, 1000.0 * tauUse, 1000.0 * tdUse, simcVelKP));
        summary.add(String.format(Locale.US, "top speed (|angle| <= %.0f): +%.0f / -%.0f deg/s -> maxVelDegS %.0f (0.92 x min); satPower %s (lowest power at 95%% of top)",
                FF_WIN, vTopPos, vTopNeg, sugMaxVel, Double.isNaN(sugSat) ? "not found" : String.format(Locale.US, "%.3f", sugSat)));
        for (int d = 0; d < 2; d++) {
            double meas = d == 0 ? measP : measN, used = d == 0 ? ksP : ksN;
            double vAft = avg(d == 0 ? bkVPos : bkVNeg);
            double lmP = lowMove[2 * d], lmV = lowMove[2 * d + 1];
            summary.add(String.format(Locale.US, "kS %s: breakaway ramp %s (%d runs), speed right after breakaway %s deg/s; lowest moving sweep power %s -> used kS %.3f",
                    d == 0 ? "+" : "-", Double.isNaN(meas) ? "none" : String.format(Locale.US, "%.3f", meas),
                    (d == 0 ? bkPos : bkNeg).size(), Double.isNaN(vAft) ? "-" : String.format(Locale.US, "%.0f", vAft),
                    Double.isNaN(lmP) ? "-" : String.format(Locale.US, "%.3f at %.0f deg/s", lmP, lmV), used));
        }
        summary.addAll(bkLog);
        if (mBoth >= 2) fricSummary(pwBoth, sPosBoth, sNegBoth);
        summary.add(0, String.format(Locale.US, "FF [%s]: top +%.0f / -%.0f deg/s -> maxVel %.0f; kS +%.3f / -%.3f; lowest +%.0f / -%.0f deg/s",
                winner.name(), vTopPos, vTopNeg, sugMaxVel, ksP, ksN, actVPos[0], actVNeg[0]) + tail);
    }

    /** Lowest swept power that kept a steady speed, per direction: {power +, speed +, power -, speed -} (NaN = none). */
    private double[] lowestMoving() {
        double[] out = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
        for (Map.Entry<Double, double[][]> e : ffData.entrySet()) {
            double[] md = meanDir(e.getValue());
            for (int d = 0; d < 2; d++) {
                if (Double.isNaN(out[2 * d]) && !Double.isNaN(md[d])) { out[2 * d] = e.getKey(); out[2 * d + 1] = md[d]; }
            }
        }
        return out;
    }

    /** Angular friction map at a low and a mid power: mean speed per 30 deg bin; a bin under 75% of its row median is flagged. */
    private void fricSummary(double[] pw, double[] sPos, double[] sNeg) {
        int m = pw.length;
        int mi = 0;
        double midV = 0.75 * 0.5 * (sPos[m - 1] + sNeg[m - 1]); // mid power = the one nearest 75% of top speed
        for (int j = 1; j < m; j++)
            if (Math.abs(0.5 * (sPos[j] + sNeg[j]) - midV) < Math.abs(0.5 * (sPos[mi] + sNeg[mi]) - midV)) mi = j;
        if (mi == 0 && m > 2) mi = m / 2;
        double[] show = mi > 0 ? new double[]{pw[0], pw[mi]} : new double[]{pw[0]};
        summary.add("friction map (mean deg/s in +-15 deg bins at -120/-60/0/+60/+120; '!' = under 75% of the row median; "
                + "-120 for + and +120 for - are 40 deg after the start, may include ramp-up):");
        for (double p : show) {
            double[][][] f = fric.get(r3(p));
            if (f == null) continue;
            for (int d = 0; d < 2; d++) {
                double[] sp = new double[FRIC_BINS.length];
                List<Double> got = new ArrayList<>();
                for (int b = 0; b < FRIC_BINS.length; b++) {
                    sp[b] = f[d][b][1] > 0 ? f[d][b][0] / f[d][b][1] : Double.NaN;
                    if (!Double.isNaN(sp[b])) got.add(sp[b]);
                }
                Collections.sort(got);
                double med = got.isEmpty() ? Double.NaN : got.get(got.size() / 2);
                StringBuilder sb = new StringBuilder(String.format(Locale.US, "  p %.3f %s:", p, d == 0 ? "+" : "-"));
                for (int b = 0; b < FRIC_BINS.length; b++) {
                    sb.append(String.format(Locale.US, " %+.0f %s%s", FRIC_BINS[b], Double.isNaN(sp[b]) ? "-" : String.format(Locale.US, "%.0f", sp[b]),
                            !Double.isNaN(sp[b]) && sp[b] < 0.75 * med ? "!" : ""));
                }
                summary.add(sb.toString());
            }
        }
    }

    /** Shooter-ON FF comparison: compute directional FF multiplier against the shooter-OFF FF model. */
    private void computeShooterFfScale(List<double[]> ok, String tail) {
        // Temporarily apply base (shooter-OFF) FF model with scale 1.0 to evaluate what power shooter-OFF expects
        Turret.TestParams base = baseParams();
        base.shooterFfScalePos = 1.0;
        base.shooterFfScaleNeg = 1.0;
        t.setTestParams(base);
        double ksPos = !Double.isNaN(base.kSPos) ? base.kSPos : Turret.kSPos;
        double ksNeg = !Double.isNaN(base.kSNeg) ? base.kSNeg : Turret.kSNeg;
        double sumP = 0, sumN = 0;
        int nP = 0, nN = 0;
        for (double[] row : ok) {
            double pActual = row[0], vPos = row[1], vNeg = row[2];
            double pOffPos = Math.abs(t.evalFfPower(vPos));
            double pOffNeg = Math.abs(t.evalFfPower(-vNeg));
            double dOffPos = pOffPos - ksPos, dActPos = pActual - ksPos;
            double dOffNeg = pOffNeg - ksNeg, dActNeg = pActual - ksNeg;
            if (dOffPos > 0.005 && dActPos > 0.0) { sumP += dActPos / dOffPos; nP++; }
            if (dOffNeg > 0.005 && dActNeg > 0.0) { sumN += dActNeg / dOffNeg; nN++; }
            summary.add(String.format(Locale.US, "  SHOOTER p %.2f: +%.0f (off p %.3f) / -%.0f (off p %.3f)",
                    pActual, vPos, pOffPos, vNeg, pOffNeg));
        }
        t.setTestParams(null);
        shScalePos = nP > 0 ? r3(clip(sumP / nP, 0.75, 1.35)) : 1.0;
        shScaleNeg = nN > 0 ? r3(clip(sumN / nN, 0.75, 1.35)) : 1.0;
        summary.add(0, String.format(Locale.US, "SHOOTER FF: scale +%.3f / -%.3f (%d pts)%s", shScalePos, shScaleNeg, ok.size(), tail));
    }

    private double[] shooterPowers() {
        double[] act = lastFfActivePowers;
        if (act != null && act.length >= 4) {
            double pLo = act[0], pHi = act[act.length - 1];
            return new double[]{
                    r3(pLo + 0.15 * (pHi - pLo)),
                    r3(pLo + 0.45 * (pHi - pLo)),
                    r3(pLo + 0.75 * (pHi - pLo)),
                    r3(pHi)
            };
        }
        return SH_FALLBACK_POWERS.clone();
    }

    private void afterFf() {
        if (stage == Stage.SHOOTER) {
            part = 2;
            double decBase = !Double.isNaN(lastDecel) ? lastDecel : Turret.decelDegS2;
            double kpBase = !Double.isNaN(lastPosKP) ? lastPosKP : Turret.posKP;
            double[][] shCands = new double[][]{
                    {round10(decBase), kpBase},
                    {round10(clip(0.8 * decBase, 150.0, 1500.0)), kpBase},
                    {round10(clip(0.8 * decBase, 150.0, 1500.0)), r1(clip(0.8 * kpBase, 2.0, 12.0))}
            };
            stepInit(shCands, SH_STEP_SEQ);
        } else {
            finish();
        }
    }

    // ------------------------------------------------------------------ 2. VEL: inner velocity loop & velKP tuning
    private void velInit() {
        if (!Double.isNaN(lastSimcVelKP) && lastSimcVelKP > 0.0) {
            List<Double> c = new ArrayList<>();
            c.add(0.0);
            for (double sc : VEL_SCALES) {
                double k = r5(Math.min(VEL_KP_MAX, sc * lastSimcVelKP));
                if (k > c.get(c.size() - 1)) c.add(k); // capped duplicates dropped
            }
            velCands = new double[c.size()];
            for (int j = 0; j < velCands.length; j++) velCands[j] = c.get(j);
        } else {
            velCands = VEL_FALLBACK.clone();
        }
        double vmax = lastFfParams != null && !Double.isNaN(lastFfParams.maxVelDegS)
                ? lastFfParams.maxVelDegS : Math.max(100.0, Turret.maxVelDegS);
        double v1 = round5(clip(0.45 * vmax, 70.0, 160.0));
        double v2 = round5(clip(0.75 * vmax, v1 + 25.0, 0.90 * vmax));
        velSpeeds = new double[]{v1, v2};
        int nc = velCands.length;
        velSq = new double[nc];
        velDpSum = new double[nc];
        velMaxOver = new double[nc];
        velN = new int[nc];
        velDpN = new int[nc];
        velRev = new int[nc];
        velSegN = new int[nc][velSpeeds.length * 2];
        velBad = new boolean[nc];
        coastRatios.clear();
        coastA0 = Double.NaN;
        coastV0 = 0.0;
        velCi = 0; velSi = 0; dir = 1;
        enter(0);
        moveToStart(-dir * VEL_START);
    }

    private void vel(double a, double v, double p) {
        double sp = velSpeeds[velSi];
        double da = dir * a;
        switch (phase) {
            case 0:
                if (reached(a, v)) {
                    Turret.TestParams tp = baseParams();
                    tp.velKP = velCands[velCi];
                    tp.velKI = 0.0;
                    tp.velKD = 0.0;
                    tp.maxPower = Math.max(Turret.maxPower, 1.0);
                    t.setTestParams(tp);
                    t.setVelocityCmd(dir * sp);
                    tgt = Double.NaN;
                    tgtVel = dir * sp;
                    velHasPrevP = false;
                    enter(1);
                }
                break;
            case 1: {
                if (t.isStalled()) {
                    velBad[velCi] = true;
                    summary.add(String.format(Locale.US, "velKP %.5f: stall at %.0f deg/s", velCands[velCi], dir * sp));
                    t.stop();
                    t.setTestParams(null);
                    velNextCand();
                    return;
                }
                boolean measuring = now - phaseT0 >= 0.35 && Math.abs(a) <= VEL_WIN;
                if (measuring) {
                    double ev = (dir * sp) - v;
                    velSq[velCi] += ev * ev;
                    velN[velCi]++;
                    int seg = velSi * 2 + (dir > 0 ? 0 : 1);
                    if (velSegN != null && velCi < velSegN.length && seg < velSegN[velCi].length) velSegN[velCi][seg]++;
                    velMaxOver[velCi] = Math.max(velMaxOver[velCi], dir * v - sp);
                    if (velHasPrevP) {
                        velDpSum[velCi] += Math.abs(p - velPrevP);
                        velDpN[velCi]++;
                        if (p * velPrevP < 0.0 && Math.abs(p) > 0.05 && Math.abs(velPrevP) > 0.05) velRev[velCi]++;
                    }
                    velPrevP = p;
                    velHasPrevP = true;
                }
                if (da >= VEL_END || now - phaseT0 > 3.5) {
                    coastA0 = a;
                    coastV0 = dir * v;
                    tgtVel = 0.0;
                    t.stop();
                    t.setTestParams(null);
                    enter(2);
                }
                break;
            }
            case 2:
                if (Math.abs(a) > HOLD_MAX) { coastA0 = Double.NaN; holdAt(Math.signum(a) * HOLD_MAX); }
                if (Math.abs(v) < 8.0 || now - phaseT0 > 1.5) {
                    if (!Double.isNaN(coastA0) && coastV0 >= 120.0 && Math.abs(v) < 8.0) {
                        double dist = dir * (a - coastA0);
                        if (dist > 3.0) {
                            double ratio = dist / coastV0;
                            if (ratio >= 0.035 && ratio <= 0.140) coastRatios.add(ratio);
                        }
                    }
                    coastA0 = Double.NaN;
                    if (dir > 0) {
                        dir = -1;
                    } else {
                        dir = 1;
                        if (++velSi >= velSpeeds.length) {
                            velSi = 0;
                            velNextCand();
                            return;
                        }
                    }
                    enter(0);
                    moveToStart(-dir * VEL_START);
                }
                break;
        }
    }

    private void velNextCand() {
        velCi++;
        velSi = 0;
        dir = 1;
        t.setTestParams(null);
        if (velCi >= velCands.length) {
            velResult();
            finish();
            return;
        }
        enter(0);
        moveToStart(-dir * VEL_START);
    }

    private void velResult() {
        int bestPos = -1, zeroIdx = -1;
        double bestPosRms = 1e9, zeroRms = 1e9;
        // the speed overshoot that pure FF (velKP 0) already has on this track (angle-dependent friction): not chatter
        double zeroOver = 0.0;
        for (int c = 0; c < velCands.length; c++) if (velCands[c] == 0.0 && velN[c] > 0) zeroOver = Math.max(0.0, velMaxOver[c]);
        double overLim = Math.max(55.0, zeroOver + 25.0);
        for (int c = 0; c < velCands.length; c++) {
            double rms = velN[c] > 0 ? Math.sqrt(velSq[c] / velN[c]) : Double.NaN;
            double meanDp = velDpN[c] > 0 ? velDpSum[c] / velDpN[c] : 0.0;
            boolean missingSeg = velSegN == null || c >= velSegN.length;
            if (!missingSeg) {
                for (int sn : velSegN[c]) if (sn < 3) { missingSeg = true; break; }
            }
            boolean chatter = velBad[c] || missingSeg || velN[c] < 10 || velRev[c] > 2 || meanDp > 0.06 || velMaxOver[c] > overLim;
            summary.add(String.format(Locale.US, "velKP %.5f: vel RMS %.1f deg/s, dP %.3f, rev %d, over %.0f (limit %.0f)%s",
                    velCands[c], rms, meanDp, velRev[c], Math.max(0.0, velMaxOver[c]), overLim, chatter ? "  (chatter/fail)" : ""));
            if (!chatter && !Double.isNaN(rms)) {
                if (velCands[c] == 0.0) {
                    zeroIdx = c;
                    zeroRms = rms;
                } else if (bestPos < 0 || rms < bestPosRms - 1.5) {
                    // Prefer the gentlest passing velKP > 0: Smith needs closed-loop trim against angle/direction friction
                    // (16 Dec real POS: velKP=0 stalled 7 negative steps even though VEL RMS was 0.3 deg/s lower).
                    bestPosRms = rms;
                    bestPos = c;
                }
            }
        }
        int best = bestPos >= 0 ? bestPos : zeroIdx;
        double bestRms = bestPos >= 0 ? bestPosRms : zeroRms;
        if (best < 0) {
            suggest.clear();
            summary.add(0, "VEL: no passing candidate (missing data or chatter) -> nothing suggested");
            return;
        }
        if (coastRatios.size() >= 3) {
            Collections.sort(coastRatios);
            double med = coastRatios.get(coastRatios.size() / 2);
            lastCoastSec = r3(clip(med, 0.040, 0.140));
            double smithL = !Double.isNaN(lastSmithDelay) ? lastSmithDelay : Turret.smithDelaySec;
            lastSmithTauBrake = r3(clip(lastCoastSec - smithL, 0.020, 0.060));
            suggest.put("SimpleTurret.coastSec", lastCoastSec);
            suggest.put("SimpleTurret.smithTauBrakeSec", lastSmithTauBrake);
            summary.add(String.format(Locale.US, "pure coast: median stop_dist/|v| = %.1f ms (%d stops) -> coastSec %.3f s, smithTauBrakeSec %.3f s",
                    1000.0 * med, coastRatios.size(), lastCoastSec, lastSmithTauBrake));
        }
        lastVelKP = velCands[best];
        suggest.put("SimpleTurret.velKP", velCands[best]);
        suggest.put("SimpleTurret.velKI", 0.0);
        suggest.put("SimpleTurret.velKD", 0.0);
        summary.add(0, String.format(Locale.US, "VEL: best velKP %.5f (vel RMS %.1f deg/s across %.0f/%.0f deg/s)%s",
                velCands[best], bestRms, velSpeeds[0], velSpeeds[1],
                Double.isNaN(lastCoastSec) ? "" : String.format(Locale.US, "; coastSec %.3f s", lastCoastSec)));
    }

    // ------------------------------------------------------------------ 3. POS: outer profile step tuning (and SHOOTER steps)
    private double[][] posGrid() {
        double decBase = (!Double.isNaN(lastDecel) && lastDecel > 100.0) ? lastDecel : Turret.decelDegS2;
        double cs = !Double.isNaN(lastCoastSec) ? lastCoastSec : Turret.coastSec;
        Turret.ControlMode cm = Turret.controlMode != null ? Turret.controlMode : Turret.ControlMode.SMITH_DOB;
        double[] scales = (cm != Turret.ControlMode.CASCADE && cs > 0.0) ? new double[]{1.0} : DECEL_SCALES;
        double[][] g = new double[scales.length * POS_KPS.length][];
        int j = 0;
        for (double sc : scales) {
            double dec = round10(clip(decBase * sc, 150.0, 1500.0));
            for (double kp : POS_KPS) g[j++] = new double[]{dec, kp};
        }
        return g;
    }

    private void stepInit(double[][] c, double[] seq) {
        posCands = c;
        stepSeq = seq;
        cand = 0;
        res = new double[c.length][6];
        bad = new boolean[c.length];
        enter(0);
        moveToStart(stepSeq[0]);
    }

    private void applyPosCand(int c) {
        Turret.TestParams tp = baseParams();
        tp.coastCut = 1.0;
        tp.brakeFfCut = 0.0;
        tp.velKI = 0.0;
        tp.holdEnterFrac = 0.75;
        tp.holdExitFrac = 0.96;
        double dec = posCands[c][0], kp = posCands[c][1];
        if (stage == Stage.SHOOTER) {
            // Verify with actual match FF scale (shooterFfScalePos/Neg are @CodeOnly = 1.0, never persisted)
            if (!Double.isNaN(dec)) tp.shooterDecelDegS2 = dec;
            if (!Double.isNaN(kp)) tp.shooterPosKP = kp;
        } else {
            if (!Double.isNaN(dec)) tp.decelDegS2 = dec;
            if (!Double.isNaN(kp)) tp.posKP = kp;
        }
        t.setTestParams(tp);
    }

    private void step(double a, double v) {
        if (phase == 0) {
            if (reached(a, v)) {
                applyPosCand(cand);
                k = 1;
                startStep(a);
            }
            return;
        }
        double to = stepSeq[k], d = Math.signum(to - stFrom), span = Math.abs(to - stFrom);
        if (Double.isNaN(stRise) && d * (a - stFrom) >= 0.9 * span) stRise = now - phaseT0;
        stOver = Math.max(stOver, d * (a - to));
        if (t.isStalled()) { candFail("stall cut"); return; }
        if (stOver > 15.0) { candFail(String.format(Locale.US, "overshoot %.0f deg", stOver)); return; }
        boolean in = Math.abs(a - to) <= Turret.toleranceDeg && Math.abs(v) < 20.0;
        if (in) { if (settleSince < 0) settleSince = now; } else settleSince = -1;
        boolean done = settleSince >= 0 && now - settleSince >= 0.3;
        if (!done && now - phaseT0 <= 3.0) return;
        if (k % 3 != 0) {
            double[] r = res[cand];
            double settle = done ? settleSince - phaseT0 : Double.NaN;
            if (done) { r[0] += settle; r[1]++; } else r[3]++;
            if (!Double.isNaN(stRise)) { r[4] += stRise; r[5]++; }
            r[2] = Math.max(r[2], stOver);
            summary.add(String.format(Locale.US, "%s step %+.0f: rise %.2f s, over %.1f, settle %s", label(cand), to - stFrom, stRise,
                    Math.max(0.0, stOver), done ? String.format(Locale.US, "%.2f s", settle) : "NO (3 s)"));
        }
        if (++k < stepSeq.length) startStep(a);
        else nextCand();
    }

    private String label(int c) {
        if (Double.isNaN(posCands[c][0])) return "current";
        return String.format(Locale.US, "dec %.0f posKP %.1f", posCands[c][0], posCands[c][1]);
    }

    private void startStep(double a) {
        stFrom = a; stRise = Double.NaN; stOver = -1e9;
        enter(1);
        holdAt(stepSeq[k]);
    }

    private void candFail(String why) {
        bad[cand] = true;
        summary.add(String.format(Locale.US, "%s: %s at step to %.0f", label(cand), why, stepSeq[k]));
        nextCand();
    }

    private void nextCand() {
        cand++;
        t.setTestParams(null);
        if (cand >= posCands.length) {
            stepResult();
            if (stage == Stage.SHOOTER) {
                part = 3;
                enter(0);
                moveToStart(0.0);
            } else {
                finish();
            }
            return;
        }
        enter(0);
        moveToStart(stepSeq[0]);
    }

    private void stepResult() {
        int best = -1;
        double bestT = 1e9;
        for (int c = 0; c < posCands.length; c++) {
            double[] r = res[c];
            boolean ok = !bad[c] && r[3] == 0 && r[1] > 0 && r[2] <= 3.0;
            double mean = r[1] > 0 ? r[0] / r[1] : Double.NaN;
            summary.add(String.format(Locale.US, "%s: settle %.2f s, rise %.2f s mean, max over %.1f, unsettled %.0f%s",
                    label(c), mean, r[5] > 0 ? r[4] / r[5] : Double.NaN, Math.max(0.0, r[2]), r[3], ok ? "" : "  (fails)"));
            if (ok && mean < bestT) { bestT = mean; best = c; }
        }
        if (stage == Stage.SHOOTER) {
            double baseMean = res[0][1] > 0 ? res[0][0] / res[0][1] : Double.NaN;
            boolean baseOk = !bad[0] && res[0][3] == 0 && res[0][1] > 0 && res[0][2] <= 3.0;
            boolean scaleDiff = Math.abs(shScalePos - 1.0) >= 0.03 || Math.abs(shScaleNeg - 1.0) >= 0.03;
            boolean stepDiff = best > 0 && (!baseOk || bestT < baseMean - 0.08);
            if (stepDiff) {
                shBestDecel = posCands[best][0];
                shBestPosKP = posCands[best][1];
            }
            String note;
            if (!scaleDiff && !stepDiff && baseOk) {
                note = "matches OFF (within tolerance)";
            } else {
                List<String> diffs = new ArrayList<>();
                if (scaleDiff) diffs.add(String.format(Locale.US, "ffScale +%.3f/-%.3f", shScalePos, shScaleNeg));
                if (stepDiff) diffs.add(String.format(Locale.US, "step best %s (%.2f vs base %.2f s)", label(best), bestT, baseMean));
                else if (!baseOk) diffs.add("base step failed");
                note = "DIFFERS from OFF (diagnostic only, @CodeOnly trims unchanged): " + String.join("; ", diffs);
            }
            summary.add(0, String.format(Locale.US, "SHOOTER steps: best %s (settle %.2f s vs base %.2f s, off %.2f s) -> %s",
                    best >= 0 ? label(best) : "none", best >= 0 ? bestT : Double.NaN, baseMean, lastStepSettle, note));
            return;
        }
        if (best < 0) {
            summary.add(0, "POS: no candidate with overshoot <= 3.0 deg, all settled, no stall: nothing suggested");
            return;
        }
        lastStepSettle = bestT;
        lastDecel = posCands[best][0];
        lastPosKP = posCands[best][1];
        suggest.put("SimpleTurret.decelDegS2", posCands[best][0]);
        suggest.put("SimpleTurret.posKP", posCands[best][1]);
        suggest.put("SimpleTurret.holdEnterFrac", 0.75);
        suggest.put("SimpleTurret.holdExitFrac", 0.96);
        suggest.put("SimpleTurret.velKI", 0.0);
        summary.add(0, String.format(Locale.US, "POS: best %s (settle %.2f s, max over %.1f deg)",
                label(best), bestT, Math.max(0.0, res[best][2])));
    }

    // ------------------------------------------------------------------ 4. SHOOTER part 3: 90 / 180 deg/s tracking sweep
    private void trackSweep(double a, double v) {
        if (phase == 0) {
            if (reached(a, v)) {
                Turret.TestParams tp = baseParams();
                tp.coastCut = 1.0;
                tp.brakeFfCut = 0.0;
                tp.velKI = 0.0;
                tp.holdEnterFrac = 0.75;
                tp.holdExitFrac = 0.96;
                // Verify the actual match controller (all shooter-ON trims are @CodeOnly and un-persisted)
                t.setTestParams(tp);
                enter(2); vSq = 0; vN = 0; vOn = 0; vRev = now; tgtVel = 0;
            }
            return;
        }
        double rate = phase == 2 ? 90.0 : 180.0;
        double periods = phase == 2 ? 2.0 : 3.0;
        double period = 4.0 * 120.0 / rate;
        double el = now - phaseT0;
        double x = (el % period) / period;
        double pos = x < 0.25 ? 480.0 * x : x < 0.75 ? 120.0 - 480.0 * (x - 0.25) : -120.0 + 480.0 * (x - 0.75);
        double vel = (x < 0.25 || x >= 0.75) ? rate : -rate;
        if (Math.signum(vel) != Math.signum(tgtVel)) vRev = now;
        double err = (Double.isNaN(tgt) ? a : tgt) - a;
        if (now - vRev > 0.3 && el > 0.5) {
            vSq += err * err;
            vN++;
            if (Math.abs(err) <= Turret.toleranceDeg) vOn++;
        }
        if (el >= periods * period) {
            summary.add(String.format(Locale.US, "SHOOTER sweep %.0f deg/s: RMS %.2f deg, within %.1f deg %.0f%% (0.3 s after reversal left out)",
                    rate, Math.sqrt(vSq / Math.max(1.0, vN)), Turret.toleranceDeg, 100.0 * vOn / Math.max(1.0, vN)));
            tgtVel = 0.0;
            if (phase == 2) {
                enter(3); vSq = 0; vN = 0; vOn = 0; vRev = now;
                holdAt(0.0);
                return;
            }
            summary.add(0, String.format(Locale.US, "SHOOTER VERIFY complete (%.0f rpm, ffScale +%.3f/-%.3f)",
                    shooterRpm, shScalePos, shScaleNeg));
            finish();
            return;
        }
        tgtVel = vel;
        holdAt(pos);
        t.setTargetVelocity(vel);
    }

    // ------------------------------------------------------------------ 5. AB: A (today) vs B (alternative), interleaved
    /** One comparison: TestParams fields set to aVals (today's defaults) or bVals; sweep = tracking sweeps instead of steps. */
    static final class AbComp {
        final String name, what;
        final String[] fields;
        final double[] aVals, bVals;
        final boolean sweep;
        AbComp(String name, String what, boolean sweep, String[] fields, double[] aVals, double[] bVals) {
            this.name = name; this.what = what; this.sweep = sweep; this.fields = fields; this.aVals = aVals; this.bVals = bVals;
        }
    }

    static final AbComp[] AB_COMPS = {
            new AbComp("approach", "still target: A posKP*|e| down to 0 | B floor 45 deg/s + coast cut", false,
                    new String[]{"approachVMinDegS", "coastCut"}, new double[]{0.0, 0.0}, new double[]{45.0, 1.0}),
            new AbComp("slowTarget", "moving target 15-35 deg/s: A v_cmd = fv + ... | B wait, then 45 deg/s bursts", true,
                    new String[]{"slowTargetWaitVMin"}, new double[]{0.0}, new double[]{45.0}),
            new AbComp("holdBand", "HOLD: A enter 0.60 tol / exit 0.96 tol | B enter 0.85 / exit 0.98", false,
                    new String[]{"holdEnterFrac", "holdExitFrac"}, new double[]{0.60, 0.96}, new double[]{0.85, 0.98}),
            new AbComp("reverseBrake", "overshoot: A coast only | B reverse power up to 0.15", false,
                    new String[]{"reverseBrakeMax"}, new double[]{0.0}, new double[]{0.15}),
            new AbComp("brakeFfCut", "braking above v_cmd+20: A FF cut to 0 | B keep FF (velKP brakes)", false,
                    new String[]{"brakeFfCut"}, new double[]{1.0}, new double[]{0.0}),
            // A NaN = the current setting (velKI tuned; 0.002 if it is 0), so A stays "today"
            new AbComp("velKI", "inner velocity I: A velKI tuned (today) | B velKI 0 (P + FF only)", false,
                    new String[]{"velKI"}, new double[]{Double.NaN}, new double[]{0.0}),
    };
    static final int AB_REPS = 3;
    static final double[] AB_STEPS = {3, 0, 5, 0, 7, 0, 10, 0, 30, 0, 90, 0}; // absolute targets from 0: out and back
    static final double[] AB_SWEEPS = {15, 25, 35, 90};                         // deg/s, triangle over +-AB_SPAN
    static final double AB_SPAN = 45.0, AB_MOVE_SEC = 3.0, AB_SETTLED_SEC = 0.5;
    static final int AB_MAX_REV = 12;
    // accumulator slots per variant
    static final int S_SET = 0, S_SETN = 1, S_UNS = 2, S_OVMAX = 3, S_OVSUM = 4, S_FERR = 5, S_MOVES = 6, S_REV = 7,
            S_TOG = 8, S_STALL = 9, S_TSQ = 10, S_TN = 11, S_TON = 12, S_TSEC = 13, S_TIK = 14, S_N = 15;

    private int abComp, abRun, abMove, abSeg, abRev, abTog, abStall;
    private double abVelSign;
    private boolean abPowOn, abWasStalled;
    private double[][] abAcc;
    private boolean[] abBad;
    private final List<String> abVerdicts = new ArrayList<>();

    private void abInit() {
        abVerdicts.clear();
        abComp = abOnly >= 1 && abOnly <= AB_COMPS.length ? abOnly - 1 : 0;
        abCompInit();
    }

    private void abCompInit() {
        abAcc = new double[2][S_N];
        abBad = new boolean[2];
        abRun = 0;
        abStartRun();
    }

    private void abStartRun() {
        enter(0);
        moveToStart(AB_COMPS[abComp].sweep ? -AB_SPAN : 0.0);
    }

    private void abApply(int var) {
        AbComp c = AB_COMPS[abComp];
        Turret.TestParams tp = baseParams();
        try {
            for (int i = 0; i < c.fields.length; i++) Turret.TestParams.class.getField(c.fields[i]).setDouble(tp, abVal(c, var, i));
        } catch (Exception e) {
            abort("AB field " + e.getMessage());
            return;
        }
        t.setTestParams(tp);
    }

    /** A/B value; NaN = the current static setting (velKI: 0.002 if it is 0, so the comparison is never 0 vs 0). */
    static double abVal(AbComp c, int var, int i) {
        double v = var == 0 ? c.aVals[i] : c.bVals[i];
        if (!Double.isNaN(v)) return v;
        try {
            double cur = Turret.class.getField(c.fields[i]).getDouble(null);
            return c.fields[i].equals("velKI") && cur <= 0.0 ? 0.002 : cur;
        } catch (Exception e) {
            return Double.NaN;
        }
    }

    private void abResetCounters() {
        abRev = 0; abTog = 0; abStall = 0; abVelSign = 0.0;
        abPowOn = Math.abs(t.power()) > 1e-3;
        abWasStalled = t.isStalled();
    }

    private void ab(double a, double v) {
        AbComp c = AB_COMPS[abComp];
        if (phase == 0) {
            if (reached(a, v)) {
                abApply(abRun % 2);
                if (state != State.RUNNING) return;
                abMove = 0;
                abSeg = 0;
                if (c.sweep) { enter(2); holdAt(-AB_SPAN); }
                else abStartStep(a);
            }
            return;
        }
        boolean on = Math.abs(t.power()) > 1e-3;
        if (on != abPowOn) { abTog++; abPowOn = on; }
        if (Math.abs(v) > 3.0) {
            double sg = Math.signum(v);
            if (abVelSign != 0.0 && sg != abVelSign) abRev++;
            abVelSign = sg;
        }
        boolean st = t.isStalled();
        if (st && !abWasStalled) abStall++;
        abWasStalled = st;
        if (phase == 1) abStep(a, v);
        else abSweep(a, v);
    }

    private void abStartStep(double a) {
        stFrom = a; stOver = -1e9;
        enter(1);
        abResetCounters();
        holdAt(AB_STEPS[abMove]);
    }

    private void abStep(double a, double v) {
        double to = AB_STEPS[abMove], d = Math.signum(to - stFrom);
        stOver = Math.max(stOver, d * (a - to));
        boolean in = Math.abs(a - to) <= Turret.toleranceDeg && Math.abs(v) < 20.0;
        if (in) { if (settleSince < 0) settleSince = now; } else settleSince = -1;
        boolean done = settleSince >= 0 && now - settleSince >= AB_SETTLED_SEC;
        boolean tik = abRev > AB_MAX_REV;
        if (!done && !tik && now - phaseT0 < AB_MOVE_SEC) return;
        int var = abRun % 2;
        double[] r = abAcc[var];
        r[S_MOVES]++;
        if (done) { r[S_SET] += settleSince - phaseT0; r[S_SETN]++; } else r[S_UNS]++;
        double ov = Math.max(0.0, stOver);
        r[S_OVMAX] = Math.max(r[S_OVMAX], ov);
        r[S_OVSUM] += ov;
        r[S_FERR] += Math.abs(a - to);
        r[S_REV] += abRev;
        r[S_TOG] += abTog;
        r[S_STALL] += abStall;
        if (tik) {
            r[S_TIK]++;
            abBad[var] = true;
            summary.add(String.format(Locale.US, "AB%d %s %s: tik-tik abort (> %d reversals) at step %.0f -> %.0f; its other runs skipped",
                    abComp + 1, AB_COMPS[abComp].name, var == 0 ? "A" : "B", AB_MAX_REV, stFrom, to));
            abNextRun();
            return;
        }
        if (++abMove < AB_STEPS.length) abStartStep(a);
        else abNextRun();
    }

    private void abSweep(double a, double v) {
        if (phase == 2) { // 1 s at -span between sweeps, not measured
            if (now - phaseT0 >= 1.0) {
                enter(3);
                abResetCounters();
                vSq = 0; vN = 0; vOn = 0; vRev = now; tgtVel = 0;
            }
            return;
        }
        double rate = AB_SWEEPS[abSeg], cycles = rate > 50.0 ? 2.0 : 1.0, period = 4.0 * AB_SPAN / rate;
        double el = now - phaseT0, x = (el % period) / period;
        double pos = x < 0.5 ? -AB_SPAN + 4.0 * AB_SPAN * x : 3.0 * AB_SPAN - 4.0 * AB_SPAN * x;
        double vel = x < 0.5 ? rate : -rate;
        if (Math.signum(vel) != Math.signum(tgtVel)) vRev = now;
        double err = (Double.isNaN(tgt) ? a : tgt) - a;
        if (now - vRev > 0.3 && el > 0.5) {
            vSq += err * err;
            vN++;
            if (Math.abs(err) <= Turret.toleranceDeg) vOn++;
        }
        boolean tik = abRev > AB_MAX_REV + 2 * (int) cycles;
        if (el >= cycles * period || tik) {
            int var = abRun % 2;
            double[] r = abAcc[var];
            r[S_TSQ] += vSq; r[S_TN] += vN; r[S_TON] += vOn; r[S_TSEC] += el;
            r[S_REV] += abRev; r[S_TOG] += abTog; r[S_STALL] += abStall;
            tgtVel = 0.0;
            holdAt(-AB_SPAN);
            if (tik) {
                r[S_TIK]++;
                abBad[var] = true;
                summary.add(String.format(Locale.US, "AB%d %s %s: tik-tik abort (> %d reversals) in the %.0f deg/s sweep; its other runs skipped",
                        abComp + 1, AB_COMPS[abComp].name, var == 0 ? "A" : "B", AB_MAX_REV, rate));
                abNextRun();
                return;
            }
            if (++abSeg < AB_SWEEPS.length) enter(2);
            else abNextRun();
            return;
        }
        tgtVel = vel;
        holdAt(pos);
        t.setTargetVelocity(vel);
    }

    private void abNextRun() {
        t.setTestParams(null);
        while (++abRun < 2 * AB_REPS && abBad[abRun % 2]) { /* skip a tik-tik variant */ }
        if (abRun < 2 * AB_REPS) { abStartRun(); return; }
        abResult();
        if (abOnly == 0 && ++abComp < AB_COMPS.length) { abCompInit(); return; }
        summary.addAll(0, abVerdicts);
        summary.add(0, "AB: nothing applied. A on the gamepad saves ONLY the suggested B values listed below (Tuna's call).");
        finish();
    }

    /** {name, value A, value B, lowerBetter(1/0), absolute tie margin} rows for this comparison. */
    private void abResult() {
        AbComp c = AB_COMPS[abComp];
        double[] A = abAcc[0], B = abAcc[1];
        List<Object[]> rows = new ArrayList<>();
        if (c.sweep) {
            rows.add(new Object[]{"track RMS deg", rms(A), rms(B), true, 0.1});
            rows.add(new Object[]{"time in tol %", inTol(A), inTol(B), false, 2.0});
            rows.add(new Object[]{"reversals /s", per(A[S_REV], A[S_TSEC]), per(B[S_REV], B[S_TSEC]), true, 0.05});
            rows.add(new Object[]{"power on/off /s", per(A[S_TOG], A[S_TSEC]), per(B[S_TOG], B[S_TSEC]), true, 0.1});
        } else {
            rows.add(new Object[]{"settle s (mean)", per(A[S_SET], A[S_SETN]), per(B[S_SET], B[S_SETN]), true, 0.03});
            rows.add(new Object[]{"unsettled moves", A[S_UNS], B[S_UNS], true, 0.5});
            rows.add(new Object[]{"overshoot max deg", A[S_OVMAX], B[S_OVMAX], true, 0.2});
            rows.add(new Object[]{"overshoot mean deg", per(A[S_OVSUM], A[S_MOVES]), per(B[S_OVSUM], B[S_MOVES]), true, 0.1});
            rows.add(new Object[]{"final |e| mean deg", per(A[S_FERR], A[S_MOVES]), per(B[S_FERR], B[S_MOVES]), true, 0.1});
            rows.add(new Object[]{"reversals /move", per(A[S_REV], A[S_MOVES]), per(B[S_REV], B[S_MOVES]), true, 0.1});
            rows.add(new Object[]{"power on/off /move", per(A[S_TOG], A[S_MOVES]), per(B[S_TOG], B[S_MOVES]), true, 0.2});
        }
        rows.add(new Object[]{"stall cuts", A[S_STALL], B[S_STALL], true, 0.5});
        rows.add(new Object[]{"tik-tik aborts", A[S_TIK], B[S_TIK], true, 0.5});
        int wa = 0, wb = 0;
        List<String> lines = new ArrayList<>();
        for (Object[] row : rows) {
            double a = (Double) row[1], b = (Double) row[2], eps = (Double) row[4];
            boolean lower = (Boolean) row[3];
            String w;
            if (Double.isNaN(a) && Double.isNaN(b)) w = "=";
            else if (Double.isNaN(a)) w = "B";
            else if (Double.isNaN(b)) w = "A";
            else if (Math.abs(a - b) <= eps + 0.05 * Math.max(Math.abs(a), Math.abs(b))) w = "=";
            else w = (a < b) == lower ? "A" : "B";
            if (w.equals("A")) wa++;
            if (w.equals("B")) wb++;
            lines.add(String.format(Locale.US, "   %-19s A %7.2f  B %7.2f  -> %s", (String) row[0], a, b, w));
        }
        boolean bSafe = B[S_STALL] <= A[S_STALL] && B[S_TIK] == 0;
        boolean pickB = bSafe && wb >= wa + 2;
        StringBuilder vals = new StringBuilder();
        for (int i = 0; i < c.fields.length; i++)
            vals.append(String.format(Locale.US, "%s%s A %s B %s", i > 0 ? ", " : "", c.fields[i], fmtV(abVal(c, 0, i)), fmtV(abVal(c, 1, i))));
        String verdict = String.format(Locale.US, "AB%d %s: A wins %d, B wins %d -> suggested %s  [%s; %s]",
                abComp + 1, c.name, wa, wb, pickB ? "B" : "A (keep today)", c.what, vals);
        summary.add(verdict);
        summary.addAll(lines);
        abVerdicts.add(verdict);
        if (pickB) {
            for (int i = 0; i < c.fields.length; i++) {
                Object val;
                try {
                    double bv = abVal(c, 1, i);
                    if (Double.isNaN(bv)) continue;
                    val = Turret.class.getField(c.fields[i]).getType() == boolean.class ? (Object) (bv > 0.5) : (Object) bv;
                } catch (Exception e) {
                    continue;
                }
                suggest.put("SimpleTurret." + c.fields[i], val);
            }
        }
    }

    private static String fmtV(double v) { return Double.isNaN(v) ? "?" : String.valueOf(v); }
    private static double per(double sum, double n) { return n > 0 ? sum / n : Double.NaN; }
    private static double rms(double[] r) { return r[S_TN] > 0 ? Math.sqrt(r[S_TSQ] / r[S_TN]) : Double.NaN; }
    private static double inTol(double[] r) { return r[S_TN] > 0 ? 100.0 * r[S_TON] / r[S_TN] : Double.NaN; }

    // ------------------------------------------------------------------ helpers
    static double avg(List<Double> l) {
        double s = 0;
        for (double x : l) s += x;
        return l.isEmpty() ? Double.NaN : s / l.size();
    }

    static double clip(double x, double lo, double hi) { return Math.max(lo, Math.min(hi, x)); }
    static double r1(double x) { return Math.round(x * 10.0) / 10.0; }
    static double r3(double x) { return Math.round(x * 1000.0) / 1000.0; }
    static double r4(double x) { return Math.round(x * 10000.0) / 10000.0; }
    static double r5(double x) { return Math.round(x * 100000.0) / 100000.0; }
    static double round5(double x) { return Math.round(x / 5.0) * 5.0; }
    static double round10(double x) { return Math.round(x / 10.0) * 10.0; }

    /** Linear through (s, p), extrapolated at the ends: power for speed x. */
    static double inv(double[] s, double[] p, double x) {
        int n = s.length, j = 1;
        while (j < n - 1 && x > s[j]) j++;
        return p[j - 1] + (p[j] - p[j - 1]) * (x - s[j - 1]) / (s[j] - s[j - 1]);
    }

    /** "field: old -> new" lines for the screen before A. */
    public List<String> diffLines() {
        List<String> out = new ArrayList<>();
        for (Map.Entry<String, Object> e : suggest.entrySet()) {
            String f = e.getKey().substring(e.getKey().indexOf('.') + 1);
            Object old;
            try { old = Turret.class.getField(f).get(null); } catch (Exception ex) { old = "?"; }
            out.add(f + ": " + str(old) + " -> " + str(e.getValue()));
        }
        return out;
    }

    static String str(Object o) { return o instanceof double[] ? Arrays.toString((double[]) o) : String.valueOf(o); }
}
