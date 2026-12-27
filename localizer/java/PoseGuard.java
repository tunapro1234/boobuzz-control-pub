package org.firstinspires.ftc.teamcode.localizers;

/**
 * Pinpoint odometry pose guard (pure Java 8, zero FTC/Pedro dependencies).
 *
 * Filters REV Control Hub I2C glitches observed on goBILDA Pinpoint odometry computers before
 * they reach the EKF, path follower, turret aim solver, or shot engine:
 *   - One-sample (0,0,0) NOT_READY dropouts (I2C read stalls 90-137 ms)
 *   - Frozen repeat frames (FAULT_BAD_READ or identical READY sample while moving)
 *   - Non-finite values, off-field coordinates, impossible speed/turn/position jumps
 *   - Mid-match Pinpoint reboots (CALIBRATING or READY trace jumping to origin corner)
 *   - Failed setPose writes (verifies one of the next verifySamples READY reads matches the
 *     written pose propagated by velocity, else signals rewriteNeeded() up to verifyRewrites times)
 *
 * After any reject, a sample is only accepted as the Nth (confirmSamples = 3) consecutive clean,
 * mutually consistent sample (never force-accepted). While rejected, out() coasts on the last
 * good velocity for up to coastSec (0.35 s), then transitions to LOST (pose held, valid() false).
 */
public final class PoseGuard {
    /** Enable/disable guard (false = pass raw pose through in EkfLocalizer). */
    public static boolean enabled = true;
    /** Optional Pinpoint CRC check (firmware >= 3 only; bench test before match use). */
    public static boolean pinpointCrc = false;
    /** Fastest legal translational speed (in/s). */
    public static double maxSpeedIps = 100.0;
    /** Fastest legal turn rate (deg/s). */
    public static double maxTurnDps = 600.0;
    /** Distance gate slack (in). */
    public static double gateSlackIn = 1.5;
    /** Heading gate slack (deg). */
    public static double gateSlackDeg = 5.0;
    /** Exact (0,0,0) is flagged as a failed read when last good pose is farther than this from origin (in). */
    public static double originNearIn = 6.0;
    /** Margin outside field walls before flagging R_OFF_FIELD (in). */
    public static double fieldMarginIn = 6.0;
    /** Consecutive clean, mutually consistent samples required to re-lock after a reject. */
    public static int confirmSamples = 3;
    /** Maximum dead-reckoning coast duration before entering LOST (s). */
    public static double coastSec = 0.35;
    /** setPose verification: translational tolerance (in). */
    public static double verifyTolIn = 2.0;
    /** setPose verification: heading tolerance (deg). */
    public static double verifyTolDeg = 2.0;
    /** setPose verification: READY samples checked before requesting a rewrite. */
    public static int verifySamples = 3;
    /** setPose verification: maximum rewrites before latching LOST. */
    public static int verifyRewrites = 3;

    /** Device status ordinals (matching GoBildaPinpointDriver.DeviceStatus); UNKNOWN = no status available. */
    public static final int UNKNOWN = -1, NOT_READY = 0, READY = 1, CALIBRATING = 2, BAD_READ = 7;

    public enum State { OK, STALE, COAST, LOST }

    /** Bitmask flags returned by rejectBits(). */
    public static final int R_STATUS = 1, R_NONFINITE = 2, R_ORIGIN = 4, R_OFF_FIELD = 8, R_JUMP = 16, R_TURN = 32,
            R_SPEED = 64, R_OMEGA = 128, R_SETPOSE = 256, R_UNCONFIRMED = 512, R_REBOOT = 1024;

    private double fieldMin = Double.NEGATIVE_INFINITY, fieldMax = Double.POSITIVE_INFINITY;
    private boolean has = false;
    private double gx, gy, gh, gvx, gvy, gw; // last good pose (in, rad) and velocity (in/s, rad/s)
    private long goodNs;
    private double ox, oy, oh;               // guarded output pose
    private boolean hasPrev = false;
    private double px, py, ph;               // previous raw sample (for stale-frame detection)
    private boolean needConfirm = false, sampleTaken = false;
    private int latch = 0;                   // R_REBOOT / R_SETPOSE: LOST until next reset()
    private int streak = 0;
    private double cx, cy, ch;               // last confirmation candidate
    private long cNs;
    private boolean verifying = false, rewrite = false, verifyGaveUp = false;
    private double wx, wy, wh;               // written pose (setPose)
    private long wNs, lastNs;
    private int verifyMisses = 0, rewrites = 0;
    private State state = State.LOST;
    private int bits = 0;
    private int rejectsTotal = 0;

    /** Sets field wall bounds (e.g. 1.5, 142.5 in); samples farther than fieldMarginIn outside are rejected. */
    public void setField(double wallMin, double wallMax) {
        fieldMin = wallMin;
        fieldMax = wallMax;
    }

    /** Records an intentional pose reset (start pose, wall reset, or manual vision snap) and begins verification. */
    public void reset(double x, double y, double h, long nowNs) {
        boolean live = has && (state == State.OK || state == State.STALE);
        take(x, y, h, live ? gvx : 0.0, live ? gvy : 0.0, live ? gw : 0.0, nowNs);
        sampleTaken = false;
        latch = 0;
        rewrites = 0;
        verifyGaveUp = false;
        startVerify(x, y, h, nowNs);
    }

    /** Call after re-writing writtenX/Y/H() to the hardware localizer in response to rewriteNeeded(). */
    public void rewritten(long nowNs) {
        rewrites++;
        startVerify(writtenX(), writtenY(), writtenH(), nowNs);
    }

    private void startVerify(double x, double y, double h, long nowNs) {
        verifying = true;
        verifyMisses = 0;
        rewrite = false;
        wx = x; wy = y; wh = h; wNs = nowNs;
    }

    /** Clears all history so the next clean sample initializes the guard fresh. */
    public void clear() {
        has = false;
        sampleTaken = false;
        hasPrev = false;
        needConfirm = false;
        latch = 0;
        verifying = false;
        streak = 0;
        state = State.LOST;
    }

    /**
     * Feeds one raw odometry sample: pose (in, in, rad), velocity (in/s, in/s, rad/s),
     * device status ordinal (or UNKNOWN), and monotonic timestamp (ns).
     */
    public void update(double x, double y, double h, double vx, double vy, double w, int status, long nowNs) {
        lastNs = nowNs;
        boolean ready = status == READY || status == UNKNOWN;
        boolean same = hasPrev && x == px && y == py && h == ph;
        hasPrev = true;
        px = x; py = y; ph = h;

        if (sampleTaken && status == CALIBRATING) latch = R_REBOOT;
        if (sampleTaken && !verifying && status == READY && !(x == 0.0 && y == 0.0 && h == 0.0)
                && Math.hypot(x, y) <= originNearIn && Math.hypot(gx, gy) > originNearIn) latch = R_REBOOT;

        bits = 0;
        rewrite = false;
        boolean stale = same && (status == BAD_READ
                || ready && (Math.hypot(vx, vy) > 2.0 || Math.abs(Math.toDegrees(w)) > 10.0));
        if (stale && latch == 0) {
            hold(nowNs, State.STALE);
            return;
        }
        bits |= latch;
        if (!ready) bits |= R_STATUS;
        if (!finite(x, y, h, vx, vy, w)) bits |= R_NONFINITE;
        if (has && x == 0.0 && y == 0.0 && h == 0.0 && Math.hypot(gx, gy) > originNearIn) bits |= R_ORIGIN;
        if (x < fieldMin - fieldMarginIn || x > fieldMax + fieldMarginIn
                || y < fieldMin - fieldMarginIn || y > fieldMax + fieldMarginIn) {
            bits |= R_OFF_FIELD;
        }
        if (Math.hypot(vx, vy) > maxSpeedIps) bits |= R_SPEED;
        if (Math.abs(Math.toDegrees(w)) > maxTurnDps) bits |= R_OMEGA;
        if (has) {
            double age = (nowNs - goodNs) / 1e9;
            if (!(Math.hypot(x - gx, y - gy) <= maxSpeedIps * age + gateSlackIn)) bits |= R_JUMP;
            if (!(angleDeg(h - gh) <= maxTurnDps * age + gateSlackDeg)) bits |= R_TURN;
        }
        if (verifying && ready && (bits & (R_NONFINITE | R_REBOOT)) == 0) {
            boolean match = Math.hypot(x - writtenX(), y - writtenY()) <= verifyTolIn
                    && angleDeg(h - writtenH()) <= verifyTolDeg;
            if (match) {
                verifying = false;
                take(x, y, h, vx, vy, w, nowNs);
                sampleTaken = true;
                return;
            }
            bits |= R_SETPOSE;
            if (++verifyMisses >= Math.max(1, verifySamples)) {
                if (rewrites < verifyRewrites) rewrite = true;
                else { verifying = false; verifyGaveUp = true; latch = R_SETPOSE; }
            }
        }
        if (bits == 0 && has && needConfirm) {
            boolean agrees = streak > 0
                    && Math.hypot(x - cx, y - cy) <= maxSpeedIps * (nowNs - cNs) / 1e9 + gateSlackIn
                    && angleDeg(h - ch) <= maxTurnDps * (nowNs - cNs) / 1e9 + gateSlackDeg;
            streak = agrees ? streak + 1 : 1;
            cx = x; cy = y; ch = h; cNs = nowNs;
            if (streak < confirmSamples) bits = R_UNCONFIRMED;
        }
        if (bits == 0) {
            take(x, y, h, vx, vy, w, nowNs);
            sampleTaken = true;
            return;
        }
        if ((bits & R_UNCONFIRMED) == 0) {
            streak = 0;
            needConfirm = true;
            rejectsTotal++;
        }
        hold(nowNs, null);
    }

    private void take(double x, double y, double h, double vx, double vy, double w, long nowNs) {
        has = true;
        gx = ox = x; gy = oy = y; gh = oh = h;
        gvx = finite(vx) ? vx : 0.0;
        gvy = finite(vy) ? vy : 0.0;
        gw = finite(w) ? w : 0.0;
        goodNs = nowNs;
        needConfirm = false;
        streak = 0;
        state = State.OK;
    }

    private void hold(long nowNs, State within) {
        if (!has) {
            state = State.LOST;
            return;
        }
        double age = (nowNs - goodNs) / 1e9, t = Math.min(age, coastSec);
        ox = gx + gvx * t;
        oy = gy + gvy * t;
        oh = gh + gw * t;
        state = latch != 0 || age > coastSec ? State.LOST : within != null ? within : State.COAST;
    }

    private static double angleDeg(double rad) {
        return Math.toDegrees(Math.abs(Math.atan2(Math.sin(rad), Math.cos(rad))));
    }

    private static boolean finite(double... v) {
        for (double d : v) if (Double.isNaN(d) || Double.isInfinite(d)) return false;
        return true;
    }

    public boolean has() { return has; }
    public double x() { return ox; }
    public double y() { return oy; }
    public double h() { return oh; }
    public double vx() { return gvx; }
    public double vy() { return gvy; }
    public double omega() { return gw; }
    public State state() { return state; }

    /** True when samples stopped while the robot was stationary (< 2 in/s, < 5 deg/s) with no reboot/setPose latch. */
    public boolean heldStill() {
        return has && latch == 0 && Math.hypot(gvx, gvy) < 2.0 && Math.abs(Math.toDegrees(gw)) < 5.0;
    }

    /** False while LOST (turret should hold and shots should pause). */
    public boolean valid() { return state != State.LOST; }
    /** Reject reason bitmask (R_* constants; 0 when accepted or stale). */
    public int rejectBits() { return bits; }
    /** Milliseconds elapsed since the last accepted clean sample. */
    public double goodAgeMs(long nowNs) { return has ? (nowNs - goodNs) / 1e6 : Double.NaN; }
    public int rejectsTotal() { return rejectsTotal; }
    /** True when the last setPose was not reflected by the hardware localizer and should be rewritten. */
    public boolean rewriteNeeded() { return rewrite; }
    public double writtenX() { return wx + gvx * (lastNs - wNs) / 1e9; }
    public double writtenY() { return wy + gvy * (lastNs - wNs) / 1e9; }
    public double writtenH() { return wh + gw * (lastNs - wNs) / 1e9; }
    /** True when setPose failed verification after verifyRewrites attempts (latched LOST until next reset). */
    public boolean verifyGaveUp() { return verifyGaveUp; }
}
