package org.firstinspires.ftc.teamcode.tuning;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Engine of "TEST 3 - Shooter tunar" (opmodes/test/ShooterTunar). Pure Java, no FTC imports: the desk test
 * tools/shooter_tune/tunar runs it against a simulated shooter and the real Shooter.java.
 *
 * Units are the ones of Shooter.java: u = power * V / 12 (12 V-equivalent power), rpm = wheel rpm,
 * law u = kS + kV*target + kP*err + kI*integral(err dt), err in rpm (filtered), dt in seconds.
 *
 * Each loop the caller applies cmd(), runs shooter.update(), then calls step() with that update's readings.
 * A new command is therefore written one loop after step() returned it; step() marks the first sample taken
 * in the loop that wrote it as the step time (that is when the power changes).
 *
 * Stages: MOTOR (shooter1 alone -> stop -> shooter2 alone: verify both motors drive and match direction),
 * FF (open-loop power steps, fit kS/kV), PLANT (high-power pulse for exact FSA deadTime/b0 + large step-down for K/tau),
 * NOISE (FF-only hold at 1000 and top rpm: noise, DFT peak, one-encoder-rev speed), RELAY (Ku, Pu),
 * gains (lambda STABLE / FAST, Tyreus-Luyben, SIMC_PID, FSA family), VALIDATE (spinup + 100 ms drop recovery), DONE.
 */
public final class ShooterTunarCore {
    // ---- plan (plain constants on purpose: this tool has no settings)
    // Stage 0: single-motor health & direction check (shooter1 alone -> stop -> shooter2 alone)
    static final double MOTOR_U = 1.0, MOTOR_RUN_SEC = 1.40, MOTOR_MIN_RUN_SEC = 0.25, MOTOR_MAX_RPM = 650.0;
    static final double MOTOR_STOP_RPM = 40.0, MOTOR_PAUSE_MIN = 0.50, MOTOR_PAUSE_MAX = 3.00;
    static final double MOTOR_SETTLE_MIN = 0.40, MOTOR_SETTLE_MAX = 3.00;
    static final double MOTOR_MIN_PEAK_RPM = 80.0, MOTOR_RATIO_LO = 0.65, MOTOR_RATIO_HI = 1.55;
    static final double FF_U0 = 0.35, FF_DU = 0.05, FF_U_MAX = 1.0, FF_MIN_RPM = 250;
    // 12 Dec robot run: the wheel's time constant is ~0.68 s (not 0.25), so a step needs >= 2 s and a flatter slope
    // before it counts as steady (first run: up/down differed by up to 96 rpm at the same power).
    static final double MIN_HOLD = 2.0, STEADY_SEC = 1.0, SLOPE_WIN = 0.5, STEADY_SLOPE = 15, HOLD_TIMEOUT = 6.0;
    /** FF fit over the working speed range (prefer 750-1550 rpm near shooting speeds; fallback 600-1600, stiff 400-1600). */
    static final double FF_FIT_LO = 750, FF_FIT_HI = 1550, FF_FIT_LO_WIDE = 600, FF_FIT_HI_WIDE = 1600, FF_FIT_LO_STIFF = 400, FF_SAT_POWER = 0.98;
    static final double OVERSPEED = 100; // 12 Dec: 50 skipped NOISE@1250 and STABLE on a 45 rpm FF miss
    // Stage 2: large-signal PLANT ID (high-power pulse 650 -> ~1030 rpm for exact FSA L/b0 + 1150 -> 650 step-down for K/tau)
    static final double PLANT_LOW = 650, PLANT_HIGH = 1150, PLANT_PULSE_U = 0.90, PLANT_PULSE_MAX_SEC = 0.45;
    static final double PLANT_PULSE_STOP_DROP = 220.0, PLANT_POST_PULSE_GRACE = 0.40, PLANT_COOL_MAX_SEC = 8.0;
    static final double PLANT_PULSE_TAIL_SEC = 0.25, PLANT_HI_HOLD = 2.2, PLANT_WIN = 2.5, COAST_TAU_SEC = 0.79;
    static final double PLANT_PULSE_MAX_RMSE = 80.0;
    // 12 Dec robot run: tau ~ 0.68 s, so FF-only step 1000 -> 1250 rpm needs ~3 s (> 4*tau) to settle before measuring noise
    static final double NOISE_LOW = 1000, NOISE_SETTLE = 3.0, NOISE_WIN = 3.0, STAGE_COOL_MAX_SEC = 6.0;
    static final double RELAY_RPM = 1100, RELAY_D = 0.05, RELAY_SETTLE = 1.5, RELAY_MAX_SEC = 8;
    static final int RELAY_CYCLES = 8, RELAY_SKIP = 2;
    static final double VAL_LOW = 600, VAL_LOW_HOLD = 2.2, VAL_HOLD = 2.6, VAL_STEADY = 1.2, VAL_BAND = 20, SMOOTH_SEC = 0.1;
    /** Synthetic ball-drop disturbance during VALIDATE: 140 ms FLOAT coast (~-170 rpm real ball drop), then 2.0 s recovery. */
    static final double VAL_DROP_SEC = 0.140, VAL_REC_HOLD = 2.0;
    /** Ignore overspeed while slowing down to VAL_LOW from the previous candidate's top speed. */
    static final double VAL_COOL_GRACE = 1.2;
    /** Stable-rpm preference: kP * noise std may move the power by at most this much (plain PI / FSA with 25 ms LPF). */
    static final double MAX_JITTER = 0.01;
    static final double MAX_JITTER_FSA = 0.018;
    /** Derivative power jitter limit (with Shooter D_TAU_SEC = 0.06 s -> kD * noise / 0.06 <= 0.008). */
    static final double MAX_D_JITTER_NUM = 0.00048;

    public static final int MASK_BOTH = 0, MASK_MOTOR1 = 1, MASK_MOTOR2 = 2;

    public enum Kind { OFF, OPEN, VELOCITY }
    public enum Stage { IDLE, MOTOR, FF, PLANT, NOISE, RELAY, VALIDATE, DONE, ABORTED }

    public static final class Gains {
        public final String name;
        public final double kS, kV, kP, kI, kD;
        public final double deadTimeSec, plantAccel, rpmFilterTauSec, iZoneRpm;
        public final double kQ, bangBandRpm;
        public final boolean clamped;
        public Gains(String name, double kS, double kV, double kP, double kI, boolean clamped) {
            this(name, kS, kV, kP, kI, 0.0, 0.0, 0.0, 0.0, 60.0, 0.0, 0.0, clamped);
        }
        public Gains(String name, double kS, double kV, double kP, double kI, double kD, boolean clamped) {
            this(name, kS, kV, kP, kI, kD, 0.0, 0.0, 0.0, 60.0, 0.0, 0.0, clamped);
        }
        public Gains(String name, double kS, double kV, double kP, double kI, double kD,
                     double deadTimeSec, double plantAccel, double rpmFilterTauSec, double iZoneRpm, boolean clamped) {
            this(name, kS, kV, kP, kI, kD, deadTimeSec, plantAccel, rpmFilterTauSec, iZoneRpm, 0.0, 0.0, clamped);
        }
        public Gains(String name, double kS, double kV, double kP, double kI, double kD,
                     double deadTimeSec, double plantAccel, double rpmFilterTauSec, double iZoneRpm,
                     double kQ, double bangBandRpm, boolean clamped) {
            this.name = name; this.kS = kS; this.kV = kV; this.kP = kP; this.kI = kI; this.kD = kD;
            this.deadTimeSec = deadTimeSec; this.plantAccel = plantAccel;
            this.rpmFilterTauSec = rpmFilterTauSec; this.iZoneRpm = iZoneRpm;
            this.kQ = kQ; this.bangBandRpm = bangBandRpm;
            this.clamped = clamped;
        }
        String line() {
            String fsa = deadTimeSec > 0.0
                    ? String.format(Locale.US, "  L %.3fs b0 %.0f tf %.3fs iz %.0f", deadTimeSec, plantAccel, rpmFilterTauSec, iZoneRpm)
                    : "";
            String nl = (kQ > 0.0 ? String.format(Locale.US, " kQ %.6f", kQ) : "")
                    + (bangBandRpm > 0.0 ? String.format(Locale.US, " bang %.0f", bangBandRpm) : "");
            return String.format(Locale.US, "%-14s kS %.4f  kV %.7f  kP %.6f  kI %.6f  kD %.6f%s%s%s",
                    name, kS, kV, kP, kI, kD, fsa, nl, clamped ? "  (clamped)" : "");
        }
    }

    /** What the caller writes this loop. OPEN: u (power = u * 12 / V, motorMask 0=BOTH, 1=MOTOR1, 2=MOTOR2). VELOCITY: target with gains. */
    public static final class Cmd {
        public Kind kind = Kind.OFF;
        public double u, target;
        public int motorMask = MASK_BOTH;
        public Gains gains;
        /** True on the first loop of a new VALIDATE candidate so caller resets Shooter controller state. */
        public boolean reset;
    }

    // ---- inputs
    private final double top, ticksPerRev, wheelPerMotor, encSign;
    private final Gains current;
    // ---- state
    private final Cmd cmd = new Cmd();
    private Stage stage = Stage.IDLE;
    private int phase;
    private double t0, phaseT, lastT = Double.NaN;
    private double raw, filt, rev = Double.NaN, rev4 = Double.NaN, volts, power;
    private boolean pendingApply;
    private double applyT = Double.NaN;
    private String status = "press A to start";
    private String abortReason = "";
    private final List<String> notes = new ArrayList<>();
    private final List<String> stageTimes = new ArrayList<>();
    private double stageStart;
    private double dtSum, dtMax;
    private int dtN;
    private final Hold hold = new Hold();
    private final List<double[]> win = new ArrayList<>();

    public ShooterTunarCore(double topRpm, double ticksPerRev, double wheelPerMotor, boolean encoderReversed, Gains current) {
        this.top = topRpm;
        this.ticksPerRev = ticksPerRev;
        this.wheelPerMotor = wheelPerMotor;
        this.encSign = encoderReversed ? -1.0 : 1.0;
        this.current = current;
    }

    // ================================================================== public API
    public void start(double t) {
        t0 = t;
        notes.clear();
        stageTimes.clear();
        startMotorCheck(t);
    }

    public void abort(String why) {
        if (stage == Stage.DONE || stage == Stage.ABORTED || stage == Stage.IDLE) { off(); return; }
        abortReason = why;
        endStage(lastT);
        stage = Stage.ABORTED;
        status = "ABORTED: " + why;
        off();
    }

    public boolean running() { return stage != Stage.IDLE && stage != Stage.DONE && stage != Stage.ABORTED; }
    public Stage stage() { return stage; }
    public Cmd cmd() { return cmd; }
    public String status() { return status; }
    public double revRpm() { return rev; }
    public double rev4Rpm() { return rev4; }
    public double topRpm() { return top; }

    /** One loop: readings of the shooter.update() that just ran. Returns the command for the next loop. */
    public Cmd step(double t, double rawRpm, double filtRpm, int ticks, double batteryV, double powerOut) {
        if (!Double.isNaN(lastT)) {
            double dt = t - lastT;
            dtSum += dt; dtN++; dtMax = Math.max(dtMax, dt);
        }
        lastT = t;
        raw = rawRpm; filt = filtRpm; volts = batteryV; power = powerOut;
        cmd.reset = false;
        pushTicks(t, ticks);
        rev = revRpm(t, ticks, 1);
        rev4 = revRpm(t, ticks, 4);
        if (pendingApply) { applyT = t; pendingApply = false; }
        switch (stage) {
            case MOTOR: stepMotorCheck(t); break;
            case FF: stepFF(t); break;
            case PLANT: stepPlant(t); break;
            case NOISE: stepNoise(t); break;
            case RELAY: stepRelay(t); break;
            case VALIDATE: stepValidate(t); break;
            default: off(); break;
        }
        return cmd;
    }

    // ================================================================== commands
    private void open(double u) {
        open(u, MASK_BOTH, null);
    }

    private void open(double u, int mask) {
        open(u, mask, null);
    }

    private void open(double u, int mask, Gains keepFilterGains) {
        if (cmd.kind != Kind.OPEN || Math.abs(cmd.u - u) > 1e-9 || cmd.motorMask != mask) {
            pendingApply = true; applyT = Double.NaN;
        }
        cmd.kind = Kind.OPEN; cmd.u = u; cmd.target = 0; cmd.motorMask = mask;
        cmd.gains = keepFilterGains; cmd.reset = false;
    }

    private void vel(double target, Gains g) {
        vel(target, g, false);
    }

    private void vel(double target, Gains g, boolean reset) {
        target = Math.min(target, top);
        if (cmd.kind != Kind.VELOCITY || cmd.target != target || cmd.gains != g || reset) { pendingApply = true; applyT = Double.NaN; }
        cmd.kind = Kind.VELOCITY; cmd.target = target; cmd.motorMask = MASK_BOTH; cmd.gains = g; cmd.u = 0; cmd.reset = reset;
    }

    private void off() { cmd.kind = Kind.OFF; cmd.u = 0; cmd.target = 0; cmd.motorMask = MASK_BOTH; cmd.gains = null; cmd.reset = false; }

    private void note(String s) { notes.add(s); }

    private void endStage(double t) {
        if (stage != Stage.IDLE && !Double.isNaN(t)) stageTimes.add(String.format(Locale.US, "%s %.1f s", stage, t - stageStart));
    }

    private void enter(Stage s, double t) {
        endStage(t);
        stage = s; phase = 0; phaseT = t; stageStart = t;
        win.clear();
    }

    private boolean overspeed() { return filt > top + OVERSPEED; }

    /** u for a wanted steady rpm from the fitted FF. */
    private double uFor(double rpm) { return fitKS + fitKV * rpm; }

    // ================================================================== one-encoder-rev speed
    private static final int HIST = 96;
    private final double[] histT = new double[HIST];
    private final double[] histP = new double[HIST];
    private int histN, histHead;

    private void pushTicks(double t, int ticks) {
        histHead = (histHead + 1) % HIST;
        histT[histHead] = t;
        histP[histHead] = ticks;
        if (histN < HIST) histN++;
    }

    /**
     * Wheel rpm from the time the encoder took for exactly revs * ticksPerRev ticks (interpolated between loops).
     * Cancels a once-per-encoder-rev error. Sensitive to loop timestamp jitter: 1 ms over one rev (~37 ms at 1250 rpm)
     * is ~3 %; 4 revs cut that by 4.
     */
    private double revRpm(double t, int ticks, int revs) {
        double n = revs * ticksPerRev;
        for (int k = 1; k < histN; k++) {
            int older = (histHead - k + HIST) % HIST;
            int newer = (older + 1) % HIST;
            double d = ticks - histP[older];
            if (Math.abs(d) >= n) {
                if (t - histT[older] > 0.6 * revs) return Double.NaN; // slower than one rev per 0.6 s
                double dn = Math.abs(ticks - histP[newer]);
                double frac = (n - dn) / (Math.abs(d) - dn);
                double tStar = histT[newer] + frac * (histT[older] - histT[newer]);
                double span = t - tStar;
                return span > 1e-4 ? encSign * Math.signum(d) * 60.0 * wheelPerMotor * revs / span : Double.NaN;
            }
        }
        return Double.NaN;
    }

    // ================================================================== steady hold
    /** Holds a command until the filtered rpm slope (LS over 0.5 s) stays under 40 rpm/s for 0.75 s, or 4 s. */
    private static final class Hold {
        final List<double[]> s = new ArrayList<>(); // t, filt, raw, V
        double start, steadySince, settle;
        boolean timeout;
        void reset(double t) { s.clear(); start = t; steadySince = Double.NaN; settle = Double.NaN; timeout = false; }
        boolean add(double t, double filt, double raw, double v) {
            s.add(new double[]{t - start, filt, raw, v}); // relative time keeps the slope sums well conditioned
            if (t - start < MIN_HOLD) return false;
            double sl = slope(s, t - start - SLOPE_WIN);
            if (Math.abs(sl) < STEADY_SLOPE) { if (Double.isNaN(steadySince)) steadySince = t; } else steadySince = Double.NaN;
            if (!Double.isNaN(steadySince) && t - steadySince >= STEADY_SEC) { settle = steadySince - start; return true; }
            if (t - start >= HOLD_TIMEOUT) { timeout = true; return true; }
            return false;
        }
        /** {meanRaw, stdFilt, stdRaw, meanV} over the last 0.75 s. */
        double[] stats() {
            double tEnd = s.get(s.size() - 1)[0];
            List<Double> f = new ArrayList<>(), r = new ArrayList<>(), v = new ArrayList<>();
            for (double[] x : s) if (x[0] >= tEnd - STEADY_SEC) { f.add(x[1]); r.add(x[2]); v.add(x[3]); }
            return new double[]{mean(r), std(f), std(r), mean(v)};
        }
    }

    // ================================================================== stage 0: single-motor health & direction check
    private double m1Peak, m1End, m1Dur, m2Peak, m2End, m2Dur, mPeak, motorRatio = Double.NaN;
    private String m1Status = "", m2Status = "", motorSummaryLine = "", motorHint = "";
    private boolean motorPassed;

    private void startMotorCheck(double t) {
        enter(Stage.MOTOR, t);
        m1Peak = m1End = m1Dur = m2Peak = m2End = m2Dur = mPeak = 0.0;
        motorRatio = Double.NaN;
        m1Status = m2Status = motorSummaryLine = motorHint = "";
        motorPassed = false;
        open(MOTOR_U, MASK_MOTOR1);
    }

    private void stepMotorCheck(double t) {
        if (phase == 0) {
            status = String.format(Locale.US, "MOTOR 1/2: shooter1 ONLY (u %.2f), rpm %.0f", MOTOR_U, filt);
            if (Double.isNaN(applyT)) return;
            double dt = t - applyT;
            if (Math.abs(filt) > Math.abs(mPeak)) mPeak = filt;
            if (dt >= MOTOR_RUN_SEC || (dt >= MOTOR_MIN_RUN_SEC && Math.abs(filt) >= MOTOR_MAX_RPM)) {
                m1Peak = mPeak; m1End = filt; m1Dur = dt;
                phase = 1; phaseT = t; off();
            }
        } else if (phase == 1) {
            double dt = t - phaseT;
            status = String.format(Locale.US, "MOTOR: coasting to stop (%.0f rpm)", filt);
            if ((dt >= MOTOR_PAUSE_MIN && Math.abs(filt) < MOTOR_STOP_RPM) || dt >= MOTOR_PAUSE_MAX) {
                mPeak = 0.0; phase = 2; phaseT = t;
                open(MOTOR_U, MASK_MOTOR2);
            }
        } else if (phase == 2) {
            status = String.format(Locale.US, "MOTOR 2/2: shooter2 ONLY (u %.2f), rpm %.0f", MOTOR_U, filt);
            if (Double.isNaN(applyT)) return;
            double dt = t - applyT;
            if (Math.abs(filt) > Math.abs(mPeak)) mPeak = filt;
            if (dt >= MOTOR_RUN_SEC || (dt >= MOTOR_MIN_RUN_SEC && Math.abs(filt) >= MOTOR_MAX_RPM)) {
                m2Peak = mPeak; m2End = filt; m2Dur = dt;
                phase = 3; phaseT = t; off();
            }
        } else {
            double dt = t - phaseT;
            status = String.format(Locale.US, "MOTOR: evaluating (m1 %.0f, m2 %.0f rpm)", m1Peak, m2Peak);
            if ((dt >= MOTOR_SETTLE_MIN && Math.abs(filt) < MOTOR_STOP_RPM) || dt >= MOTOR_SETTLE_MAX) {
                finishMotorCheck(t);
            }
        }
    }

    private static String evalMotor(double peakRpm) {
        if (peakRpm >= MOTOR_MIN_PEAK_RPM) return "OK";
        if (peakRpm <= -MOTOR_MIN_PEAK_RPM) return "WRONG_DIR";
        return "DEAD";
    }

    private void finishMotorCheck(double t) {
        m1Status = evalMotor(m1Peak);
        m2Status = evalMotor(m2Peak);
        if ("OK".equals(m1Status) && "OK".equals(m2Status)) {
            motorRatio = Math.abs(m1Peak) > 1.0 ? Math.abs(m2Peak) / Math.abs(m1Peak) : Double.NaN;
            boolean uneven = !Double.isNaN(motorRatio) && (motorRatio < MOTOR_RATIO_LO || motorRatio > MOTOR_RATIO_HI);
            motorPassed = true;
            motorSummaryLine = String.format(Locale.US,
                    "MOTOR CHECK PASS: shooter1 %.0f rpm, shooter2 %.0f rpm, ratio m2/m1 = %.2f%s",
                    m1Peak, m2Peak, motorRatio, uneven ? "  !! UNEVEN SPEEDS" : "");
            if (uneven) note("MOTOR: uneven single-motor speeds (ratio m2/m1 = " + fmt(motorRatio, 2) + "); check weaker motor/wiring/belt");
            startFF(t);
        } else {
            if ("OK".equals(m1Status) && "WRONG_DIR".equals(m2Status)) motorHint = "HINT: toggle Shooter.motor2Reversed";
            else if ("WRONG_DIR".equals(m1Status) && "OK".equals(m2Status)) motorHint = "HINT: toggle Shooter.motor1Reversed";
            else if ("WRONG_DIR".equals(m1Status) && "WRONG_DIR".equals(m2Status)) motorHint = "HINT: toggle Shooter.encoderReversed (or both motor1Reversed & motor2Reversed)";
            else if ("DEAD".equals(m1Status) && "DEAD".equals(m2Status)) motorHint = "HINT: check encoder cable / shooter power / battery";
            else motorHint = "HINT: check " + ("DEAD".equals(m1Status) ? "shooter1" : "shooter2") + " wiring, port, and belt";
            motorSummaryLine = "MOTOR CHECK FAIL: shooter1=" + m1Status + ", shooter2=" + m2Status;
            abort(motorSummaryLine + " (" + motorHint + ")");
        }
    }

    // ================================================================== stage 1: FF
    private final List<double[]> ffUp = new ArrayList<>();   // u, rpm, stdFilt, stdRaw, V, settle, timeout
    private final List<double[]> ffDown = new ArrayList<>();
    private final List<Integer> ffDownIdx = new ArrayList<>();
    private boolean ffGoingDown;
    private double ffU;
    private double fitKS = Double.NaN, fitKV = Double.NaN, fitR2 = Double.NaN, fitMaxRes = Double.NaN;

    private void startFF(double t) {
        enter(Stage.FF, t);
        ffUp.clear(); ffDown.clear(); ffDownIdx.clear(); ffGoingDown = false;
        fitKS = fitKV = Double.NaN;
        ffU = FF_U0;
        open(ffU);
        hold.reset(t);
    }

    private void stepFF(double t) {
        // 12 Dec Tuna: no rpm cap in the FF stage, go up to power 1.0 to see the whole curve.
        if (false && !ffGoingDown && overspeed()) {
            note(String.format(Locale.US, "FF: %.0f rpm at u %.3f is over top+%.0f: up steps stopped", filt, ffU, OVERSPEED));
            beginFfDown(t);
            return;
        }
        status = String.format(Locale.US, "FF %s step %d: u %.3f, rpm %.0f", ffGoingDown ? "down" : "up",
                (ffGoingDown ? ffDown.size() : ffUp.size()) + 1, ffU, filt);
        if (!hold.add(t, filt, raw, volts)) return;
        double[] st = hold.stats();
        double[] r = {ffU, st[0], st[1], st[2], st[3], hold.settle, hold.timeout ? 1 : 0};
        if (ffGoingDown) {
            ffDown.add(r);
            if (ffDown.size() < ffDownIdx.size()) { ffU = ffUp.get(ffDownIdx.get(ffDown.size()))[0]; open(ffU); hold.reset(t); }
            else finishFF(t);
            return;
        }
        ffUp.add(r);
        if (r[1] < -100) { abort("FF: rpm reads negative; check Shooter.encoderReversed and motor directions"); return; }
        if (ffU >= 0.85 - 1e-9 && Math.abs(ffUp.get(ffUp.size() - 1)[1]) < 50) {
            abort("FF: rpm stays ~0 at u " + fmt(ffU, 2) + "; shooter not turning or encoder not read"); return;
        }
        double next = ffU + FF_DU;
        double[] fit = fitLine(ffUp);
        if (fit != null) {
            double pred = (next - fit[0]) / fit[1];
            if (false && pred > top + 20) { // 12 Dec Tuna: no rpm cap, steps go on to u 1.0
                double uLast = fit[0] + fit[1] * (top - 30);
                next = (r[1] < top - 80 && uLast > ffU + 0.01 && uLast < next) ? uLast : Double.NaN;
            }
        }
        if (next > FF_U_MAX + 1e-9) next = ffU < FF_U_MAX - 1e-9 ? FF_U_MAX : Double.NaN; // last step exactly 1.0
        if (Double.isNaN(next)) beginFfDown(t);
        else { ffU = next; open(ffU); hold.reset(t); }
    }

    private void beginFfDown(double t) {
        ffGoingDown = true;
        ffDownIdx.clear();
        int n = ffUp.size();
        for (int i = n - 2; i >= Math.max(0, n - 3); i--) if (ffUp.get(i)[1] >= FF_MIN_RPM) ffDownIdx.add(i);
        if (ffDownIdx.isEmpty()) { finishFF(t); return; }
        ffU = ffUp.get(ffDownIdx.get(0))[0];
        open(ffU);
        hold.reset(t);
    }

    private void finishFF(double t) {
        double[] fit = fitLine(ffUp);
        if (fit == null || fit[4] < 3) { abort("FF: fewer than 3 steady points in " + (int) FF_FIT_LO_STIFF + "-" + (int) FF_FIT_HI_WIDE + " rpm, no fit"); return; }
        fitKS = fit[0]; fitKV = fit[1]; fitR2 = fit[2]; fitMaxRes = fit[3];
        for (int i = 0; i < ffDown.size(); i++) {
            double[] up = ffUp.get(ffDownIdx.get(i)), dn = ffDown.get(i);
            note(String.format(Locale.US, "FF hysteresis at u %.3f: up %.0f rpm, down %.0f rpm, down-up %+.0f rpm", up[0], up[1], dn[1], dn[1] - up[1]));
        }
        startPlant(t);
    }

    /** Fit point: rpm in the working range and motor power (u*12/V) not at its limit. Row: u, rpm, stdF, stdR, V, ... */
    static boolean inFit(double[] p, double lo, double hi) {
        return p[1] >= lo && p[1] <= hi && (p.length < 5 || p[4] <= 1.0 || p[0] * 12.0 / p[4] < FF_SAT_POWER);
    }

    static boolean inFit(double[] p) {
        return inFit(p, FF_FIT_LO_WIDE, FF_FIT_HI_WIDE);
    }

    /** Least squares u = kS + kV*rpm over working range (prefers 750-1550 rpm, falls back to 600-1600 then 400-1600 if < 3 pts). */
    static double[] fitLine(List<double[]> pts) {
        double[] tight = fitLineRange(pts, FF_FIT_LO, FF_FIT_HI);
        if (tight != null && tight[4] >= 3) return tight;
        double[] wide = fitLineRange(pts, FF_FIT_LO_WIDE, FF_FIT_HI_WIDE);
        if (wide != null && wide[4] >= 3) return wide;
        return fitLineRange(pts, FF_FIT_LO_STIFF, FF_FIT_HI_WIDE);
    }

    static double[] fitLineRange(List<double[]> pts, double lo, double hi) {
        double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (double[] p : pts) if (inFit(p, lo, hi)) { n++; sx += p[1]; sy += p[0]; sxx += p[1] * p[1]; sxy += p[1] * p[0]; }
        if (n < 2) return null;
        double den = n * sxx - sx * sx;
        if (Math.abs(den) < 1e-9) return null;
        double kv = (n * sxy - sx * sy) / den, ks = (sy - kv * sx) / n;
        if (kv <= 0) return null;
        double my = sy / n, ssr = 0, sst = 0, maxRes = 0;
        for (double[] p : pts) if (inFit(p, lo, hi)) {
            double res = p[0] - (ks + kv * p[1]);
            ssr += res * res; sst += (p[0] - my) * (p[0] - my); maxRes = Math.max(maxRes, Math.abs(res));
        }
        return new double[]{ks, kv, sst > 0 ? 1 - ssr / sst : 1, maxRes, n};
    }

    // ================================================================== stage 2: plant step + high-power pulse ID
    private double uL, uH, pulseU = PLANT_PULSE_U, y0Dn, yInfDn;
    private double[] fitDn, pulseFit; // fitDn: {tau, theta, rms}; pulseFit: {dead, b0, rms}
    private final List<double[]> pulsePre = new ArrayList<>(); // rolling pre-pulse samples: {t, raw, power, V}
    private final List<double[]> pulseWin = new ArrayList<>(); // pulse + tail samples: {t, raw, power, V}
    private int pulseStartIdx;
    private double pulseEndT = Double.NaN;
    private double plantK = Double.NaN, plantTau = Double.NaN, plantTheta = Double.NaN;
    private double fopdtDead = Double.NaN, fopdtB0 = Double.NaN;
    private boolean usedPulseId;

    private void startPlant(double t) {
        enter(Stage.PLANT, t);
        pulsePre.clear(); pulseWin.clear();
        fitDn = null; pulseFit = null;
        pulseStartIdx = 0; pulseEndT = Double.NaN; usedPulseId = false;
        uL = Math.max(0.0, Math.min(0.85, uFor(PLANT_LOW)));
        uH = Math.min(0.95, uFor(Math.min(PLANT_HIGH, top - 50)));
        if (uH < uL + 0.08) uH = Math.min(0.98, uL + 0.08);
        pulseU = Math.min(1.0, Math.max(PLANT_PULSE_U, uL + 0.25));
        if (filt > PLANT_LOW + 50.0) {
            phase = -1; // coast at 0 power from FF (> 2200 rpm) before settling at uL
            open(0.0);
        } else {
            phase = 0;
            open(uL);
            hold.reset(t);
        }
    }

    private void stepPlant(double t) {
        if (phase < 0) {
            status = String.format(Locale.US, "PLANT: cooling down (%.0f rpm)", filt);
            if (filt <= PLANT_LOW + 50.0 || t - phaseT >= PLANT_COOL_MAX_SEC) {
                phase = 0; phaseT = t;
                open(uL);
                hold.reset(t);
            }
            return;
        }
        // phase 0 settles at uL; phase 2 has a short post-pulse grace while open(uH) takes effect across dead time
        boolean postPulseGrace = phase == 2 && !Double.isNaN(pulseEndT) && t - pulseEndT <= PLANT_POST_PULSE_GRACE;
        if ((phase > 1 && !postPulseGrace) && overspeed()) { note("PLANT: overspeed, no plant model"); startNoise(t); return; }
        if (phase == 0) {
            status = String.format(Locale.US, "PLANT: settling at u %.3f (%.0f rpm)", uL, filt);
            pulsePre.add(new double[]{t, raw, power, volts});
            if (pulsePre.size() > 16) pulsePre.remove(0);
            if (!hold.add(t, filt, raw, volts)) return;
            pulseWin.clear();
            pulseWin.addAll(pulsePre);
            pulseStartIdx = pulseWin.size();
            phase = 1; win.clear();
            open(pulseU);
            return;
        }
        if (phase == 1) {
            // High-power pulse (>= 0.90 u) from ~650 up to <= top-220 rpm: high SNR for exact FSA (L, b0) ID without overspeeding on 2450+ RPM wheels
            pulseWin.add(new double[]{t, raw, power, volts});
            status = String.format(Locale.US, "PLANT: high-power pulse u %.2f, %.0f rpm", pulseU, filt);
            if (Double.isNaN(applyT)) return;
            double pulseStop = Math.max(PLANT_LOW + 180.0, top - PLANT_PULSE_STOP_DROP);
            if (t - applyT >= PLANT_PULSE_MAX_SEC || filt >= pulseStop) {
                pulseEndT = t;
                phase = 2; win.clear();
                open(uH);
            }
            return;
        }
        if (phase == 2) {
            if (!Double.isNaN(pulseEndT) && t - pulseEndT <= PLANT_PULSE_TAIL_SEC) {
                pulseWin.add(new double[]{t, raw, power, volts});
            }
            if (!Double.isNaN(applyT)) win.add(new double[]{t - applyT, raw});
            status = String.format(Locale.US, "PLANT: settling high u %.3f, %.0f rpm", uH, filt);
            if (Double.isNaN(applyT) || t - applyT < PLANT_HI_HOLD) return;
            y0Dn = meanFrom(win, PLANT_HI_HOLD - 0.4, 1);
            phase = 3; win.clear();
            open(uL);
            return;
        }
        if (!Double.isNaN(applyT)) win.add(new double[]{t - applyT, raw});
        status = String.format(Locale.US, "PLANT: step down %.0f rpm", filt);
        if (Double.isNaN(applyT) || t - applyT < PLANT_WIN) return;
        yInfDn = meanFrom(win, PLANT_WIN - 0.6, 1);
        fitDn = fitStep(win, y0Dn, yInfDn);
        double du = uH - uL;
        plantK = du > 1e-4 ? (y0Dn - yInfDn) / du : (1.0 / fitKV);
        plantTau = fitDn[0];
        fopdtDead = fitDn[1];
        fopdtB0 = plantTau > 0.01 ? plantK / plantTau : (1.0 / (fitKV * 0.65));

        pulseFit = fitPulse(pulseWin, pulseStartIdx, fitKS, fitKV);
        if (pulseFit != null && pulseFit[2] < PLANT_PULSE_MAX_RMSE) {
            plantTheta = pulseFit[0];
            plantB0 = pulseFit[1];
            usedPulseId = true;
        } else {
            plantTheta = fopdtDead;
            plantB0 = Math.max(1500.0, Math.min(6500.0, fopdtB0));
            usedPulseId = false;
            note("PLANT: pulse ID noisy or short, fell back to FOPDT step-down for (L, b0)");
        }
        if (fitDn[0] >= 1.9 || fitDn[0] <= 0.021) note("PLANT: tau at the edge of the search grid, treat it as unreliable");
        startNoise(t);
    }

    /**
     * Direct forward-model identification of the exact Shooter.java FSA state-predictor equation:
     *   dw/dt = (p <= 1e-4) ? (-w / COAST_TAU_SEC) : b0 * (u_eff(t - L) - (kS + kV * w))
     * Fits (L, b0) by simulating raw RPM forward across the high-power pulse + tail and minimizing RMSE vs measured raw RPM.
     * Two-pass coarse+fine grid (L in 0.025..0.140 s, b0 in 1500..6500). Returns {L, b0, rmse} or null.
     */
    static double[] fitPulse(List<double[]> s, int startIdx, double kS, double kV) {
        if (s == null || s.size() - startIdx < 12 || startIdx < 1) return null;
        int n = s.size();
        double[] ts = new double[n], rr = new double[n], pw = new double[n], ue = new double[n];
        for (int i = 0; i < n; i++) {
            double[] r = s.get(i);
            ts[i] = r[0]; rr[i] = r[1]; pw[i] = r[2];
            double vc = Math.max(9.0, Math.min(14.0, r[3] > 1.0 ? r[3] : 12.0));
            ue[i] = r[2] * vc / 12.0;
        }
        int pre0 = Math.max(0, startIdx - 6);
        double w0Sum = 0;
        for (int i = pre0; i < startIdx; i++) w0Sum += rr[i];
        double w0 = w0Sum / (startIdx - pre0);

        double best = Double.MAX_VALUE, bestL = 0.060, bestB0 = 3200.0;
        // Pass 1: coarse grid (24 x 26)
        for (int i = 0; i <= 23; i++) {
            double L = 0.025 + i * 0.005;
            for (int j = 0; j <= 25; j++) {
                double b0 = 1500.0 + j * 200.0;
                double sse = pulseSse(ts, rr, pw, ue, startIdx, w0, kS, kV, L, b0);
                if (sse < best) { best = sse; bestL = L; bestB0 = b0; }
            }
        }
        // Pass 2: fine grid around optimum (13 x 17)
        double lLo = Math.max(0.020, bestL - 0.012), lHi = Math.min(0.145, bestL + 0.012);
        double bLo = Math.max(1500.0, bestB0 - 300.0), bHi = Math.min(6500.0, bestB0 + 300.0);
        for (int i = 0; i <= 12; i++) {
            double L = lLo + (lHi - lLo) * i / 12.0;
            for (int j = 0; j <= 16; j++) {
                double b0 = bLo + (bHi - bLo) * j / 16.0;
                double sse = pulseSse(ts, rr, pw, ue, startIdx, w0, kS, kV, L, b0);
                if (sse < best) { best = sse; bestL = L; bestB0 = b0; }
            }
        }
        return new double[]{bestL, bestB0, Math.sqrt(best / Math.max(1, n - startIdx))};
    }

    private static double pulseSse(double[] ts, double[] rr, double[] pw, double[] ue,
                                   int startIdx, double w0, double kS, double kV, double L, double b0) {
        double wm = w0, sse = 0.0;
        int cur = 0;
        for (int j = startIdx; j < ts.length; j++) {
            double dt = ts[j] - ts[j - 1];
            if (dt <= 0.0) continue;
            double tq = ts[j] - L;
            while (cur + 1 < ts.length - 1 && ts[cur + 1] <= tq) cur++;
            double pDel = tq <= ts[0] ? pw[0] : pw[cur];
            double uDel = tq <= ts[0] ? ue[0] : ue[cur];
            double dw = pDel <= 1e-4 ? (-wm / COAST_TAU_SEC) : b0 * (uDel - (kS + kV * wm));
            wm = Math.max(0.0, wm + dw * dt);
            double e = rr[j] - wm;
            sse += e * e;
        }
        return sse;
    }

    /**
     * First order plus dead time fit of a step: y = y0 + (yInf - y0) * (1 - exp(-(t - theta)/tau)) for t > theta.
     * Two-pass coarse+fine grid search (theta 0..0.15 s, tau 0.02..2 s log) so it stays under ~50 ms on the hub.
     * Returns {tau, theta, rms residual}.
     */
    static double[] fitStep(List<double[]> s, double y0, double yInf) {
        double best = Double.MAX_VALUE, bt = 0.5, bth = 0.05;
        double dy = yInf - y0;
        // Pass 1: coarse grid (16 x 28)
        for (int i = 0; i <= 15; i++) {
            double th = i * 0.010;
            for (int j = 0; j < 28; j++) {
                double tau = 0.02 * Math.pow(100.0, j / 27.0);
                double sse = stepSse(s, y0, dy, tau, th);
                if (sse < best) { best = sse; bt = tau; bth = th; }
            }
        }
        // Pass 2: fine grid around coarse optimum (13 x 25)
        double thLo = Math.max(0.0, bth - 0.015), thHi = Math.min(0.15, bth + 0.015);
        double tauLo = Math.max(0.02, bt * 0.70), tauHi = Math.min(2.0, bt * 1.40);
        for (int i = 0; i <= 12; i++) {
            double th = thLo + (thHi - thLo) * i / 12.0;
            for (int j = 0; j < 25; j++) {
                double tau = tauLo * Math.pow(tauHi / tauLo, j / 24.0);
                double sse = stepSse(s, y0, dy, tau, th);
                if (sse < best) { best = sse; bt = tau; bth = th; }
            }
        }
        return new double[]{bt, bth, Math.sqrt(best / Math.max(1, s.size()))};
    }

    private static double stepSse(List<double[]> s, double y0, double dy, double tau, double th) {
        double sse = 0;
        for (double[] p : s) {
            double m = p[0] <= th ? y0 : y0 + dy * (1 - Math.exp(-(p[0] - th) / tau));
            double e = p[1] - m;
            sse += e * e;
        }
        return sse;
    }

    // ================================================================== stage 3: noise
    /** Per target: target, meanRaw, stdRaw, stdFilt, stdRev, ffErr, fPeak, aPeak, fEnc, fExpected, residStd, lowRms, fs, stdRev4. */
    private final List<double[]> noise = new ArrayList<>();
    private Gains ffOnly;
    private int noiseIdx;

    private void startNoise(double t) {
        enter(Stage.NOISE, t);
        noise.clear();
        ffOnly = new Gains("FF only", fitKS, fitKV, 0, 0, false);
        noiseIdx = 0;
        if (filt > top + 0.5 * OVERSPEED) {
            phase = -1; // coast down before FF-only hold if entered above top
            open(0.0);
        } else {
            phase = 0;
            vel(NOISE_LOW, ffOnly);
        }
    }

    private double noiseTarget() { return noiseIdx == 0 ? NOISE_LOW : top; }

    private void stepNoise(double t) {
        if (phase < 0) {
            status = String.format(Locale.US, "NOISE: cooling down (%.0f rpm)", filt);
            if (filt <= top || t - phaseT >= STAGE_COOL_MAX_SEC) {
                phase = 0; phaseT = t;
                vel(NOISE_LOW, ffOnly);
            }
            return;
        }
        double tgt = noiseTarget();
        if (overspeed()) { note("NOISE: overspeed at " + (int) tgt + ", stage skipped"); startRelay(t); return; }
        status = String.format(Locale.US, "NOISE: FF only at %.0f rpm, rpm %.0f", tgt, filt);
        if (Double.isNaN(applyT) || t - applyT < NOISE_SETTLE) return;
        win.add(new double[]{t - applyT, raw, filt, rev, rev4});
        if (t - applyT < NOISE_SETTLE + NOISE_WIN) return;
        noise.add(analyzeNoise(tgt, win));
        win.clear();
        if (++noiseIdx < 2) vel(noiseTarget(), ffOnly);
        else startRelay(t);
    }

    double[] analyzeNoise(double tgt, List<double[]> w) {
        int n = w.size();
        double[] tt = new double[n], x = new double[n];
        List<Double> r = new ArrayList<>(), f = new ArrayList<>(), v = new ArrayList<>(), v4 = new ArrayList<>();
        for (int i = 0; i < n; i++) {
            double[] s = w.get(i);
            tt[i] = s[0]; r.add(s[1]); f.add(s[2]);
            if (!Double.isNaN(s[3])) v.add(s[3]);
            if (!Double.isNaN(s[4])) v4.add(s[4]);
        }
        double m = mean(r);
        for (int i = 0; i < n; i++) x[i] = w.get(i)[1] - m;
        double span = tt[n - 1] - tt[0];
        double fs = (n - 1) / span;
        double fMax = Math.min(30.0, 0.5 * fs);
        double fPeak = Double.NaN, aPeak = 0;
        for (double fr = 1.0; fr <= fMax; fr += 0.05) {
            double a = dftAmp(tt, x, fr);
            if (a > aPeak) { aPeak = a; fPeak = fr; }
        }
        double low = 0;
        for (int k = 1; k / span < 3.0; k++) { double a = dftAmp(tt, x, k / span); low += a * a / 2; }
        double fEnc = Math.abs(m) / 60.0 / wheelPerMotor;
        double fExp = fEnc <= 0.5 * fs ? fEnc : Math.abs(fEnc - fs * Math.round(fEnc / fs)); // aliased if over Nyquist
        double sr = std(r);
        double resid = Math.sqrt(Math.max(0, sr * sr - aPeak * aPeak / 2));
        return new double[]{tgt, m, sr, std(f), v.size() > n / 2 ? std(v) : Double.NaN, mean(f) - tgt, fPeak, aPeak, fEnc, fExp, resid, Math.sqrt(low), fs,
                v4.size() > n / 2 ? std(v4) : Double.NaN};
    }

    /** Amplitude of the sine at f in x(t) (uneven t is fine): 2/N |sum x e^(-j 2 pi f t)|. */
    static double dftAmp(double[] t, double[] x, double f) {
        double re = 0, im = 0;
        for (int i = 0; i < t.length; i++) { double ph = 2 * Math.PI * f * t[i]; re += x[i] * Math.cos(ph); im -= x[i] * Math.sin(ph); }
        return 2.0 * Math.hypot(re, im) / t.length;
    }

    // ================================================================== stage 4: relay
    private double rc, u0, hyst, relayStart, cycleMax, cycleMin;
    private boolean relayHigh;
    private final List<double[]> cycles = new ArrayList<>(); // tStart, max, min (filled when the next cycle starts)
    private double cycleStartT = Double.NaN;
    private double ku = Double.NaN, pu = Double.NaN, relayA = Double.NaN;

    private void startRelay(double t) {
        enter(Stage.RELAY, t);
        rc = Math.min(RELAY_RPM, top - 100);
        u0 = uFor(rc);
        double nf = noise.isEmpty() ? 7 : noise.get(0)[3];
        hyst = Math.max(3, Math.min(30, 1.5 * nf));
        cycles.clear(); cycleStartT = Double.NaN;
        if (filt > top + 0.5 * OVERSPEED) {
            phase = -1; // coast down before relay settle if entered above top
            open(0.0);
        } else {
            phase = 0;
            open(u0);
        }
    }

    private void stepRelay(double t) {
        if (phase < 0) {
            status = String.format(Locale.US, "RELAY: cooling down (%.0f rpm)", filt);
            if (filt <= top || t - phaseT >= STAGE_COOL_MAX_SEC) {
                phase = 0; phaseT = t;
                open(u0);
            }
            return;
        }
        if (overspeed()) { note("RELAY: overspeed, no relay result"); computeGains(); startValidate(t); return; }
        if (phase == 0) {
            status = String.format(Locale.US, "RELAY: settling at %.0f rpm", filt);
            if (t - phaseT < RELAY_SETTLE) return;
            phase = 1; relayStart = t; relayHigh = rc - filt > 0;
            open(u0 + (relayHigh ? RELAY_D : -RELAY_D));
            return;
        }
        double e = rc - filt;
        if (!Double.isNaN(cycleStartT)) { cycleMax = Math.max(cycleMax, filt); cycleMin = Math.min(cycleMin, filt); }
        if (!relayHigh && e > hyst) {
            relayHigh = true;
            if (!Double.isNaN(cycleStartT)) cycles.add(new double[]{t - cycleStartT, cycleMax, cycleMin});
            cycleStartT = t; cycleMax = filt; cycleMin = filt;
        } else if (relayHigh && e < -hyst) {
            relayHigh = false;
        }
        open(u0 + (relayHigh ? RELAY_D : -RELAY_D));
        status = String.format(Locale.US, "RELAY: cycle %d/%d, rpm %.0f", cycles.size(), RELAY_CYCLES, filt);
        if (cycles.size() < RELAY_CYCLES && t - relayStart < RELAY_MAX_SEC) return;
        analyzeRelay();
        computeGains();
        startValidate(t);
    }

    private void analyzeRelay() {
        List<Double> per = new ArrayList<>(), amp = new ArrayList<>();
        for (int i = RELAY_SKIP; i < cycles.size(); i++) { per.add(cycles.get(i)[0]); amp.add(0.5 * (cycles.get(i)[1] - cycles.get(i)[2])); }
        if (per.size() < 3) { note("RELAY: only " + cycles.size() + " cycles, no Ku/Pu"); return; }
        pu = median(per);
        relayA = median(amp);
        if (relayA <= 1.2 * hyst || pu < 0.04 || pu > 3) {
            note(String.format(Locale.US, "RELAY: amplitude %.1f rpm vs hysteresis %.1f, period %.2f s: not usable", relayA, hyst, pu));
            pu = Double.NaN;
            return;
        }
        ku = 4 * RELAY_D / (Math.PI * Math.sqrt(relayA * relayA - hyst * hyst));
    }

    // ================================================================== gains
    private double noiseN = Double.NaN, noiseR = Double.NaN;
    private Gains stableN, fastN, simcBal, simcCrisp, stableR, fastR, tl, simcPid;
    private Gains fsaSafe, fsaBal, fsaCrisp, fsaFast, fsaLagPlus, fsaPid;
    private Gains fsaQuad25, fsaBang20;
    private double plantB0 = Double.NaN;

    private void computeGains() {
        for (double[] nz : noise) {
            noiseN = Double.isNaN(noiseN) ? nz[3] : Math.max(noiseN, nz[3]);
            if (!Double.isNaN(nz[4])) noiseR = Double.isNaN(noiseR) ? nz[4] : Math.max(noiseR, nz[4]);
        }
        if (!Double.isNaN(plantTau) && plantK > 0) {
            double theta = Math.max(0.02, Double.isNaN(plantTheta) ? 0.065 : plantTheta);
            if (Double.isNaN(plantB0) || plantB0 <= 0) {
                plantB0 = Math.max(1500.0, Math.min(6500.0, plantK / plantTau));
            }
            stableN = lambda("STABLE", 2 * plantTau, noiseN);
            fastN = lambda("FAST", plantTau, noiseN);
            simcBal = lambda("SIMC_BAL", Math.max(3.0 * theta, 0.35 * plantTau), noiseN);
            simcCrisp = lambda("SIMC_CRISP", Math.max(2.0 * theta, 0.25 * plantTau), noiseN);
            stableR = lambda("STABLE(rev)", 2 * plantTau, noiseR);
            fastR = lambda("FAST(rev)", plantTau, noiseR);

            // FSA State Predictor candidates (Manitius-Olbrot dead-time compensation):
            // Closed-loop bandwidth wc = 1 / lamCl => kP = wc / b0; 25-30 ms LPF cuts 16 Hz 1x encoder noise ~2.5x
            double deadNom = Math.max(0.030, Math.min(0.140, theta));
            fsaSafe = fsa("FSA_SAFE", 0.140, 0.0004, 35.0, deadNom, 0.025, 0.0);
            fsaBal = fsa("FSA_BAL", 0.095, 0.0005, 30.0, deadNom, 0.025, 0.0);
            fsaCrisp = fsa("FSA_CRISP", 0.070, 0.0005, 30.0, deadNom, 0.028, 0.0);
            fsaFast = fsa("FSA_FAST", 0.052, 0.0005, 25.0, deadNom, 0.030, 0.0);
            fsaLagPlus = fsa("FSA_LAG+", 0.065, 0.0005, 25.0, Math.min(0.150, deadNom + 0.015), 0.030, 0.0);
            double maxKdFsa = Double.isNaN(noiseN) ? 0.00004 : MAX_D_JITTER_NUM / Math.max(3.0, noiseN);
            fsaPid = fsa("FSA_PID", 0.070, 0.0005, 30.0, deadNom, 0.028, Math.min(0.00003, maxKdFsa));

            // Aggressive non-linear / predictive Bang-Bang FSA candidates (calm near target, full 1.0 outside):
            // kQ is capped by dimensionless stability margin 0.11 / (b0 * L) so it stays calm even on a fresh 13.5 V battery.
            double headroom = Math.max(0.20, 1.0 - (fitKS + fitKV * top));
            double kQ25 = Math.min(headroom / (25.0 * 25.0), 0.11 / Math.max(50.0, plantB0 * deadNom));
            fsaQuad25 = fsaNl("FSA_QUAD25", 0.095, 0.0005, 30.0, deadNom, 0.028, 0.0, kQ25, 0.0);
            fsaBang20 = fsaNl("FSA_BANG20", 0.095, 0.0005, 30.0, deadNom, 0.028, 0.0, 0.0, 20.0);
        }
        if (!Double.isNaN(ku)) {
            double kp = ku / 3.2, ti = 2.2 * pu;
            boolean c = !Double.isNaN(noiseN) && kp * noiseN > MAX_JITTER;
            if (c) kp = MAX_JITTER / noiseN;
            tl = new Gains("TYREUS-LUYBEN", fitKS, fitKV, kp, kp / ti, 0.0, c);
        }
        // Filtered D-on-measurement PID candidate (Td ~ 0.45 * dead_time, noise-clamped)
        Gains dBase = tl != null ? tl : simcCrisp;
        if (dBase != null && !Double.isNaN(plantTau)) {
            double theta = Math.max(0.04, Double.isNaN(plantTheta) ? 0.08 : plantTheta);
            double maxKd = Double.isNaN(noiseN) ? 0.00005 : MAX_D_JITTER_NUM / Math.max(3.0, noiseN);
            double kd = Math.min(dBase.kP * 0.45 * theta, maxKd);
            boolean c = dBase.clamped || kd >= maxKd - 1e-12;
            simcPid = new Gains("SIMC_PID", fitKS, fitKV, dBase.kP, dBase.kI, kd, c);
        }
    }

    /** FSA State Predictor + PI/PID candidate: kP = 1 / (b0 * lamCl), clamped for filtered noise jitter. */
    private Gains fsa(String name, double lamCl, double ki, double iZone, double deadSec, double tauF, double kd) {
        return fsaNl(name, lamCl, ki, iZone, deadSec, tauF, kd, 0.0, 0.0);
    }

    private Gains fsaNl(String name, double lamCl, double ki, double iZone, double deadSec, double tauF, double kd,
                        double kq, double bangBand) {
        double kp = 1.0 / (plantB0 * lamCl);
        // 25-30 ms first-order LPF attenuates 14-17 Hz once-per-rev encoder ripple by ~2.5x
        double noiseEff = Double.isNaN(noiseN) ? 3.5 : Math.max(2.0, noiseN / 2.5);
        boolean c = kp * noiseEff > MAX_JITTER_FSA;
        if (c) kp = MAX_JITTER_FSA / noiseEff;
        return new Gains(name, fitKS, fitKV, kp, ki, kd, deadSec, plantB0, tauF, iZone, kq, bangBand, c);
    }

    /**
     * Lambda (IMC/SIMC) PI for u -> rpm = K e^(-theta s)/(tau s + 1) with the FF already giving the steady power:
     * kP = tau / (K (lambda + theta)), Ti = min(tau, 4 (lambda + theta)), kI = kP / Ti (power per rpm*s).
     */
    private Gains lambda(String name, double lam, double noiseStd) {
        double kp = plantTau / (plantK * (lam + plantTheta));
        double ti = Math.min(plantTau, 4 * (lam + plantTheta));
        boolean c = !Double.isNaN(noiseStd) && kp * noiseStd > MAX_JITTER;
        if (c) kp = MAX_JITTER / noiseStd;
        return new Gains(name, fitKS, fitKV, kp, kp / ti, 0.0, c);
    }

    // ================================================================== stage 5: validate
    /** Per candidate: rise, stepOv, settle, stdFilt, stdRev, stdPower, errLow, errTop, overspeed(0/1), dropDepth, recTime, dropOv, recMaxPow. */
    private final List<Gains> cands = new ArrayList<>();
    private final List<double[]> vres = new ArrayList<>();
    private final List<double[]> lowWin = new ArrayList<>();
    private final List<double[]> hiWin = new ArrayList<>();
    private int candIdx;

    private void startValidate(double t) {
        enter(Stage.VALIDATE, t);
        cands.clear(); vres.clear();
        cands.add(current);
        if (stableN != null) { cands.add(stableN); cands.add(fastN); }
        if (tl != null) cands.add(tl);
        if (simcPid != null) cands.add(simcPid);
        if (fsaBal != null) {
            cands.add(fsaBal); cands.add(fsaCrisp); cands.add(fsaFast); cands.add(fsaPid);
            cands.add(fsaQuad25); cands.add(fsaBang20);
        }
        candIdx = 0;
        vel(VAL_LOW, cands.get(0), true);
    }

    private void stepValidate(double t) {
        Gains g = cands.get(candIdx);
        String phName = phase == 0 ? "low" : phase == 1 ? "step" : phase == 2 ? "drop" : "recover";
        status = String.format(Locale.US, "VALIDATE %d/%d %s (%s): tgt %.0f, rpm %.0f",
                candIdx + 1, cands.size(), g.name, phName, cmd.target, filt);
        // Do not trip overspeed while slowing down to VAL_LOW from the previous candidate's top speed
        boolean coolingDown = phase == 0 && (Double.isNaN(applyT) || t - applyT < VAL_COOL_GRACE);
        boolean over = !coolingDown && overspeed();
        if (!Double.isNaN(applyT)) win.add(new double[]{t - applyT, filt, rev, power});
        double dur = phase == 0 ? VAL_LOW_HOLD : phase == 1 ? VAL_HOLD : phase == 2 ? VAL_DROP_SEC : VAL_REC_HOLD;
        if (!over && (Double.isNaN(applyT) || t - applyT < dur)) return;
        if (!over && phase == 0) {
            lowWin.clear(); lowWin.addAll(win);
            phase = 1; win.clear();
            vel(top, g, false);
            return;
        }
        if (!over && phase == 1) {
            hiWin.clear(); hiWin.addAll(win);
            phase = 2; win.clear();
            open(0.0, MASK_BOTH, g); // 100 ms FLOAT coast (~-135 rpm synthetic ball drop), keeping candidate's LPF continuous
            return;
        }
        if (!over && phase == 2) {
            phase = 3; win.clear();
            vel(top, g, false); // recover back to top rpm
            return;
        }
        vres.add(over ? new double[]{Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, 1,
                        Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN}
                : validateMetrics(lowWin, hiWin, win, VAL_LOW, top));
        if (over) note("VALIDATE: " + g.name + " went over top+" + (int) OVERSPEED + " rpm, stopped");
        if (++candIdx < cands.size()) { phase = 0; win.clear(); vel(VAL_LOW, cands.get(candIdx), true); }
        else finish(t);
    }

    static double[] validateMetrics(List<double[]> low, List<double[]> hi, List<double[]> rec, double lowTgt, double topTgt) {
        double tl = low.get(low.size() - 1)[0], th = hi.get(hi.size() - 1)[0];
        List<Double> y0 = new ArrayList<>(), fL = new ArrayList<>();
        List<Double> fH = new ArrayList<>(), rH = new ArrayList<>(), pH = new ArrayList<>();
        for (double[] s : low) {
            if (s[0] >= tl - 0.5) y0.add(s[1]);
            if (s[0] >= tl - VAL_STEADY) fL.add(s[1]);
        }
        double base = mean(y0), d = topTgt - base, t10 = Double.NaN, t90 = Double.NaN, max = -1e9, lastOut = 0;
        boolean outAtEnd = false;
        for (int i = 0; i < hi.size(); i++) {
            double[] s = hi.get(i);
            // step shape on a 0.1 s trailing mean, so single noisy samples do not count as overshoot
            double sum = 0; int n = 0;
            for (int j = i; j >= 0 && hi.get(j)[0] >= s[0] - SMOOTH_SEC; j--) { sum += hi.get(j)[1]; n++; }
            double y = sum / n;
            if (Double.isNaN(t10) && y >= base + 0.1 * d) t10 = s[0];
            if (Double.isNaN(t90) && y >= base + 0.9 * d) t90 = s[0];
            max = Math.max(max, y);
            boolean out = Math.abs(y - topTgt) > VAL_BAND;
            if (out) lastOut = s[0];
            outAtEnd = out;
            if (s[0] >= th - VAL_STEADY) { fH.add(s[1]); if (!Double.isNaN(s[2])) rH.add(s[2]); pH.add(s[3]); }
        }
        double settle = outAtEnd ? Double.NaN : lastOut;
        double steadyHi = mean(fH);

        // Synthetic ball-drop recovery metrics (phase 3): nadir, recovery time, recovery IAE, true dynamic overshoot, top-speed steady noise
        double minY = 1e9, tMin = 0.0, recTime = Double.NaN, recMaxSmooth = -1e9, recMaxPow = 0.0, iaeRec = 0.0;
        List<Double> fR = new ArrayList<>(), rR = new ArrayList<>(), pR = new ArrayList<>();
        if (rec != null && !rec.isEmpty()) {
            double trEnd = rec.get(rec.size() - 1)[0];
            int minIdx = 0;
            for (int i = 0; i < rec.size(); i++) {
                double[] s = rec.get(i);
                recMaxPow = Math.max(recMaxPow, s[3]);
                if (s[0] <= 0.35 && s[1] < minY) { minY = s[1]; tMin = s[0]; minIdx = i; }
                if (i > 0 && s[0] <= 0.60) {
                    double dt = Math.max(0.0, s[0] - rec.get(i - 1)[0]);
                    iaeRec += Math.max(0.0, topTgt - s[1]) * dt;
                }
                if (s[0] >= trEnd - 0.80) { fR.add(s[1]); if (!Double.isNaN(s[2])) rR.add(s[2]); pR.add(s[3]); }
            }
            for (int i = minIdx; i < rec.size(); i++) {
                double[] s = rec.get(i);
                double sum = 0; int n = 0;
                for (int j = i; j >= 0 && rec.get(j)[0] >= s[0] - 0.08; j--) { sum += rec.get(j)[1]; n++; }
                double ym = sum / n;
                if (Double.isNaN(recTime) && s[1] >= topTgt - VAL_BAND) recTime = s[0] - tMin;
                if (s[0] >= tMin + 0.08) recMaxSmooth = Math.max(recMaxSmooth, ym);
            }
        }
        double steadyRec = fR.size() > 3 ? mean(fR) : steadyHi;
        double dropDepth = minY < 1e8 ? Math.max(0.0, topTgt - minY) : Double.NaN;
        double stOv = Math.max(0.0, max - Math.max(topTgt, steadyHi));
        double dropOv = recMaxSmooth > -1e8 ? Math.max(0.0, recMaxSmooth - Math.max(topTgt, steadyRec)) : Double.NaN;
        double stdFiltTop = fR.size() > 3 ? 0.5 * (std(fH) + std(fR)) : std(fH);
        double stdRevTop = (rH.size() > 3 && rR.size() > 3) ? 0.5 * (std(rH) + std(rR))
                : (rH.size() > 3 ? std(rH) : Double.NaN);
        double stdPowTop = pR.size() > 3 ? 0.5 * (std(pH) + std(pR)) : std(pH);
        double iaeNorm = !Double.isNaN(dropDepth) && dropDepth > 40.0 ? iaeRec * (170.0 / dropDepth) : iaeRec;

        return new double[]{t90 - t10, stOv, settle,
                stdFiltTop, stdRevTop, stdPowTop, mean(fL) - lowTgt, steadyRec - topTgt, 0,
                dropDepth, recTime, dropOv, recMaxPow, iaeNorm};
    }

    /**
     * Principled control-theory validation cost (lower = better).
     * Scores drop-normalized recovery time + recovery IAE (rpm*s under target), quadratic overshoot penalties
     * above steady state (step & post-drop), top-speed steady error/wobble, and a chatter hinge on top-speed stdPow.
     */
    public static double score(double[] v) {
        if (v == null || v[8] > 0) return Double.POSITIVE_INFINITY;
        double ov = Math.max(0.0, v[1]);
        double dov = v.length > 11 && !Double.isNaN(v[11]) ? Math.max(0.0, v[11]) : 0.0;
        double drop = v.length > 9 && !Double.isNaN(v[9]) ? Math.max(40.0, v[9]) : 170.0;
        double rec = v.length > 10 ? (Double.isNaN(v[10]) ? VAL_REC_HOLD + 1.0 : v[10]) : 0.0;
        double recNorm = rec * (170.0 / drop);
        double iae = v.length > 13 && !Double.isNaN(v[13]) ? v[13] : 0.0;
        double errTop = Math.abs(v[7]);
        double stdRpm = Double.isNaN(v[3]) ? 0.0 : v[3];
        double stdPow = Double.isNaN(v[5]) ? 0.0 : v[5];
        double stEx = Math.max(0.0, ov - 10.0);
        double chatter = 10.0 * stdPow + 250.0 * Math.pow(Math.max(0.0, stdPow - 0.03), 2);
        return 12.0 * recNorm + 0.06 * iae
                + 0.02 * ov + 0.005 * stEx * stEx
                + 0.10 * dov + 0.008 * dov * dov
                + 0.04 * errTop + 0.04 * stdRpm + chatter;
    }

    /** Candidate indices ranked by overshoot-penalized score() ascending (best first). */
    List<Integer> ranking() {
        List<Integer> idx = new ArrayList<>();
        for (int i = 0; i < vres.size(); i++) if (vres.get(i)[8] == 0) idx.add(i);
        Collections.sort(idx, (a, b) -> Double.compare(score(vres.get(a)), score(vres.get(b))));
        return idx;
    }

    /** Best safe candidate selected by validation score (never picks an overspeed candidate). */
    public Gains best() {
        List<Integer> rk = ranking();
        if (!rk.isEmpty()) return cands.get(rk.get(0));
        if (simcBal != null) return simcBal;
        return stableN;
    }

    private void finish(double t) {
        endStage(t);
        stage = Stage.DONE;
        off();
        Gains w = best();
        status = w != null
                ? String.format(Locale.US, "DONE: BEST %s kP %.6f kI %.6f kD %.6f", w.name, w.kP, w.kI, w.kD)
                : "DONE (no plant model, see summary)";
    }

    // ================================================================== results
    /** Short lines for the Driver Station. */
    public List<String> resultLines() {
        List<String> l = new ArrayList<>();
        if (!motorSummaryLine.isEmpty()) l.add(motorSummaryLine);
        if (!motorHint.isEmpty()) l.add(motorHint);
        if (!Double.isNaN(fitKS)) l.add(String.format(Locale.US, "FF: kS %.4f kV %.7f R2 %.4f", fitKS, fitKV, fitR2));
        if (!Double.isNaN(plantTau)) l.add(String.format(Locale.US, "Plant: K %.0f tau %.3fs | FSA L %.3fs b0 %.0f (%s)",
                plantK, plantTau, plantTheta, plantB0, usedPulseId ? "pulse" : "fopdt"));
        for (double[] n : noise) l.add(String.format(Locale.US, "Noise %.0f: std raw %.1f filt %.1f rev %.1f  peak %.1f Hz %.1f rpm (x%.2f enc rev)",
                n[0], n[2], n[3], n[4], n[6], n[7], n[6] / n[9]));
        if (!Double.isNaN(ku)) l.add(String.format(Locale.US, "Relay: Ku %.6f  Pu %.3f s  a %.1f rpm", ku, pu, relayA));
        if (simcBal != null && simcCrisp != null)
            l.add(String.format(Locale.US, "SIMC_BAL kP %.6f kI %.6f | SIMC_CRISP kP %.6f kI %.6f", simcBal.kP, simcBal.kI, simcCrisp.kP, simcCrisp.kI));
        if (simcPid != null)
            l.add(String.format(Locale.US, "SIMC_PID kP %.6f kI %.6f kD %.6f", simcPid.kP, simcPid.kI, simcPid.kD));
        List<Integer> rk = ranking();
        for (int i = 0; i < rk.size(); i++) {
            double[] v = vres.get(rk.get(i));
            String recS = Double.isNaN(v[10]) ? "-" : String.format(Locale.US, "%.0fms", v[10] * 1000.0);
            l.add(String.format(Locale.US, "%d. %s sc %.2f | rec %s dov %.0f | stOv %.0f p %.2f",
                    i + 1, cands.get(rk.get(i)).name, score(v), recS, v[11], v[1], v[12]));
        }
        return l;
    }

    /** Full text for the summary file. */
    public String summary() {
        StringBuilder b = new StringBuilder();
        b.append("TEST 3 - Shooter tunar summary\n");
        b.append("Result: ").append(stage == Stage.ABORTED ? "ABORTED (" + abortReason + ")" : stage.toString()).append('\n');
        b.append(String.format(Locale.US, "Top rpm %.0f, ticksPerRev %.0f, wheelPerMotor %.4f, loop dt mean %.1f ms max %.1f ms\n",
                top, ticksPerRev, wheelPerMotor, dtN > 0 ? 1000 * dtSum / dtN : Double.NaN, 1000 * dtMax));
        b.append("Stage times: ").append(String.join(", ", stageTimes)).append('\n');
        b.append("Units: u = power*V/12. kS [u], kV [u/rpm], kP [u/rpm], kI [u/(rpm*s)] (Shooter.java integrates err*dt in seconds).\n\n");

        b.append("0. Motor check (single-motor health & direction, u = ").append(fmt(MOTOR_U, 2)).append(")\n");
        if (!m1Status.isEmpty()) {
            b.append(String.format(Locale.US, "   shooter1 (u %.2f ONLY): %-9s  peak %+6.1f rpm  end %+6.1f rpm  (%.2f s)\n",
                    MOTOR_U, m1Status, m1Peak, m1End, m1Dur));
            b.append(String.format(Locale.US, "   shooter2 (u %.2f ONLY): %-9s  peak %+6.1f rpm  end %+6.1f rpm  (%.2f s)\n",
                    MOTOR_U, m2Status, m2Peak, m2End, m2Dur));
            b.append("   ").append(motorSummaryLine).append('\n');
            if (!motorHint.isEmpty()) b.append("   ").append(motorHint).append('\n');
        } else {
            b.append("   not completed\n");
        }
        b.append('\n');

        b.append("1. FF (open loop power steps)\n   u       rpm     std filt  std raw  V      settle s\n");
        for (double[] p : ffUp) b.append(String.format(Locale.US, "   %.3f  %7.1f  %6.1f    %6.1f   %.2f  %s%s\n", p[0], p[1], p[2], p[3], p[4],
                Double.isNaN(p[5]) ? "-" : fmt(p[5], 2), p[6] > 0 ? " (4 s timeout)" : ""));
        if (!Double.isNaN(fitKS)) b.append(String.format(Locale.US, "   Fit (%.0f-%.0f rpm, power < 0.98): kS %.4f  kV %.7f  R2 %.5f  max residual %.4f u (= %.0f rpm)\n",
                FF_FIT_LO, FF_FIT_HI, fitKS, fitKV, fitR2, fitMaxRes, fitMaxRes / fitKV));
        b.append('\n');

        b.append("2. Plant ID (high-power pulse for FSA L/b0 + large step-down for K/tau)\n");
        if (!Double.isNaN(plantTau)) {
            if (pulseFit != null) {
                b.append(String.format(Locale.US, "   High-power pulse (u %.2f from %.0f rpm): L %.3f s, b0 %.0f rpm/(u*s) (rms %.1f rpm)%s\n",
                        pulseU, PLANT_LOW, pulseFit[0], pulseFit[1], pulseFit[2], usedPulseId ? "  [USED FOR FSA]" : "  [rejected]"));
            }
            b.append(String.format(Locale.US, "   Step-down u %.3f -> %.3f (%.0f -> %.0f rpm): K %.0f rpm/u (1/kV = %.0f), tau %.3f s, fopdt dead %.3f s (rms %.1f)\n",
                    uH, uL, y0Dn, yInfDn, plantK, 1 / fitKV, plantTau, fopdtDead, fitDn[2]));
            b.append(String.format(Locale.US, "   Active model: K %.0f rpm/u, tau %.3f s, deadTime %.3f s, plantAccel %.0f rpm/(u*s)\n",
                    plantK, plantTau, plantTheta, plantB0));
        } else b.append("   no result\n");
        b.append('\n');

        b.append("3. Noise (closed loop, FF only, kP = kI = 0)\n");
        for (double[] n : noise) {
            b.append(String.format(Locale.US, "   %.0f rpm: mean %.1f (FF error %+.1f), std raw %.1f, filtered %.1f, one-encoder-rev %.1f, four-encoder-rev %.1f rpm\n",
                    n[0], n[1], n[5], n[2], n[3], n[4], n[13]));
            b.append(String.format(Locale.US, "      DFT peak %.2f Hz, amplitude %.1f rpm; encoder rev %.2f Hz (expected %.2f Hz at %.0f Hz sampling), ratio %.3f\n",
                    n[6], n[7], n[8], n[9], n[12], n[6] / n[9]));
            b.append(String.format(Locale.US, "      std without that sine %.1f rpm; rms below 3 Hz %.1f rpm\n", n[10], n[11]));
        }
        b.append("   one/four-encoder-rev = (position change of exactly 1 or 4 encoder turns) / time: no once-per-rev error, but loop\n")
         .append("   timestamp jitter adds noise (1 ms over one rev at 1250 rpm ~ 34 rpm). If one-rev std >> four-rev std, that is timing.\n");
        b.append(String.format(Locale.US, "   Noise used for gains: normal (filtered rpm, what Shooter.java uses) %.1f rpm; one-encoder-rev %.1f rpm\n", noiseN, noiseR));
        b.append(String.format(Locale.US, "   Power jitter = kP * noise. Limit %.3f u => kP <= %.6f (normal) / %.6f (one-rev)\n",
                MAX_JITTER, MAX_JITTER / noiseN, MAX_JITTER / noiseR));
        b.append('\n');

        b.append("4. Relay\n");
        if (!Double.isNaN(ku)) b.append(String.format(Locale.US, "   around %.0f rpm, d %.3f u, hysteresis %.1f rpm, %d cycles: amplitude %.1f rpm, Pu %.3f s, Ku %.6f u/rpm\n",
                rc, RELAY_D, hyst, cycles.size(), relayA, pu, ku));
        else b.append("   no result\n");
        b.append('\n');

        b.append("5. Gains (same kS/kV from the FF fit)\n");
        b.append("   Plain PI/PID (deadTime=0) + FSA State Predictor candidates (deadTime & b0 from high-power pulse ID, 25-30 ms LPF)\n");
        for (Gains g : new Gains[]{stableN, fastN, tl, simcPid, fsaBal, fsaCrisp, fsaFast, fsaPid,
                fsaQuad25, fsaBang20}) if (g != null)
            b.append("      ").append(g.line()).append('\n');
        b.append("      ").append(current.line()).append("   (now)\n\n");

        b.append(String.format(Locale.US, "6. Validate (step %.0f -> %.0f rpm + %.0f ms synthetic ball drop & %.1f s recovery)\n",
                VAL_LOW, top, VAL_DROP_SEC * 1000.0, VAL_REC_HOLD));
        b.append("   score = 12*recNorm + 0.06*IAEn + stOvPen + 0.10*dOv + 0.008*dOv^2 + 0.04*errTop + 0.04*stdTop + chatter(stdPTop) (lower = better)\n");
        b.append("   gains           score  rise  stOv  settle  drop  recMs  dropOv  pMax  stdRpm  stdPow  err low/top\n");
        for (int i = 0; i < vres.size(); i++) {
            double[] v = vres.get(i);
            if (v[8] > 0) { b.append(String.format(Locale.US, "   %-14s  overspeed, stopped\n", cands.get(i).name)); continue; }
            b.append(String.format(Locale.US, "   %-14s  %5.2f  %.2f  %4.1f  %6s  %4.0f  %5s  %6.1f  %.2f  %6.1f  %.4f  %+.1f/%+.1f\n",
                    cands.get(i).name, score(v), v[0], v[1],
                    Double.isNaN(v[2]) ? " never" : String.format(Locale.US, "%5.2fs", v[2]),
                    v[9], Double.isNaN(v[10]) ? "never" : String.format(Locale.US, "%4.0f", v[10] * 1000.0),
                    v[11], v[12], v[3], v[5], v[6], v[7]));
        }
        List<Integer> rk = ranking();
        b.append("   Rank (lowest score first): ");
        for (int i = 0; i < rk.size(); i++) b.append(i == 0 ? "" : ", ").append(i + 1).append(". ").append(cands.get(rk.get(i)).name);
        b.append("\n\n");

        b.append("7. Recommendation\n");
        Gains winner = best();
        if (winner != null) {
            b.append("   BEST (selected by ball-recovery + overshoot-penalized score): ").append(winner.name).append('\n');
            b.append("   Auto-saved to Shooter (single clean law, shotRecoveryKP = 0).\n");
            b.append("\n   Selected settings:\n");
            b.append(settingsBlock(winner)).append("\n   Previous robot settings (to go back):\n").append(settingsBlock(current));
        } else {
            b.append("   No plant model: no recommended gains. Only FF values:\n").append(String.format(Locale.US, "   Shooter.kS = %.4f\n   Shooter.kV = %.7f\n", fitKS, fitKV));
        }
        if (!notes.isEmpty()) { b.append("\nNotes:\n"); for (String s : notes) b.append("   ").append(s).append('\n'); }
        return b.toString();
    }

    private static String settingsBlock(Gains g) {
        return String.format(Locale.US,
                "   Shooter.kS = %.4f\n   Shooter.kV = %.7f\n   Shooter.kP = %.6f\n   Shooter.kI = %.6f\n   Shooter.kD = %.6f\n"
                        + "   Shooter.kQ = %.6f\n   Shooter.bangBandRpm = %.1f\n"
                        + "   Shooter.deadTimeSec = %.4f\n   Shooter.plantAccel = %.1f\n   Shooter.rpmFilterTauSec = %.4f\n   Shooter.iZoneRpm = %.1f\n   Shooter.shotRecoveryKP = 0.0\n",
                g.kS, g.kV, g.kP, g.kI, g.kD, g.kQ, g.bangBandRpm, g.deadTimeSec, g.plantAccel, g.rpmFilterTauSec, g.iZoneRpm);
    }

    // ---- results for the desk test
    public boolean motorPassed() { return motorPassed; }
    public String motor1Status() { return m1Status; }
    public String motor2Status() { return m2Status; }
    public double motor1Peak() { return m1Peak; }
    public double motor2Peak() { return m2Peak; }
    public double motorRatio() { return motorRatio; }
    public boolean usedPulseId() { return usedPulseId; }
    public double pulseRmse() { return pulseFit != null ? pulseFit[2] : Double.NaN; }
    public double fitKS() { return fitKS; }
    public double fitKV() { return fitKV; }
    public double plantTau() { return plantTau; }
    public double plantK() { return plantK; }
    public double plantTheta() { return plantTheta; }
    public double plantAccel() { return plantB0; }
    public double ku() { return ku; }
    public Gains stable() { return stableN; }
    public Gains fast() { return fastN; }
    public Gains simcBal() { return simcBal; }
    public Gains simcCrisp() { return simcCrisp; }
    public Gains tyreusLuyben() { return tl; }
    public Gains simcPid() { return simcPid; }
    public Gains fsaSafe() { return fsaSafe; }
    public Gains fsaBal() { return fsaBal; }
    public Gains fsaCrisp() { return fsaCrisp; }
    public Gains fsaFast() { return fsaFast; }
    public Gains fsaLagPlus() { return fsaLagPlus; }
    public Gains fsaPid() { return fsaPid; }
    public Gains fsaQuad25() { return fsaQuad25; }
    public Gains fsaBang20() { return fsaBang20; }
    public List<double[]> noiseResults() { return noise; }
    /** Validation row of a gain set (see validateMetrics), or null. */
    public double[] validation(Gains g) { int i = cands.indexOf(g); return i >= 0 && i < vres.size() ? vres.get(i) : null; }

    // ================================================================== small math
    static double mean(List<Double> v) { double s = 0; for (double x : v) s += x; return v.isEmpty() ? Double.NaN : s / v.size(); }
    static double std(List<Double> v) {
        if (v.size() < 2) return Double.NaN;
        double m = mean(v), s = 0;
        for (double x : v) s += (x - m) * (x - m);
        return Math.sqrt(s / (v.size() - 1));
    }
    static double median(List<Double> v) { List<Double> c = new ArrayList<>(v); Collections.sort(c); int n = c.size(); return n % 2 == 1 ? c.get(n / 2) : 0.5 * (c.get(n / 2 - 1) + c.get(n / 2)); }
    static double meanFrom(List<double[]> s, double from, int col) { List<Double> v = new ArrayList<>(); for (double[] x : s) if (x[0] >= from) v.add(x[col]); return mean(v); }
    /** Least squares slope of column 1 vs column 0 for samples with t >= from. */
    static double slope(List<double[]> s, double from) {
        double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (double[] p : s) if (p[0] >= from) { n++; sx += p[0]; sy += p[1]; sxx += p[0] * p[0]; sxy += p[0] * p[1]; }
        double den = n * sxx - sx * sx;
        return n < 3 || den <= 0 ? Double.MAX_VALUE : (n * sxy - sx * sy) / den;
    }
    private static String fmt(double v, int d) { return String.format(Locale.US, "%." + d + "f", v); }
}
