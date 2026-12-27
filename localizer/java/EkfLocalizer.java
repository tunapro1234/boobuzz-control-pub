package org.firstinspires.ftc.teamcode.localizers;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.HashMap;
import java.util.Map;

/**
 * Standalone Pedro Pathing 3 Localizer fusing goBILDA Pinpoint + PoseGuard + AdaptiveEkf + Limelight 3A.
 *
 * Pipeline:
 *   PinpointLocalizer -> PoseGuard (I2C glitch & frozen-frame filter) -> AdaptiveEkf (Limelight fusion).
 *
 * Key integration guarantees:
 *   - Single source of truth for Pedro's Follower, turret aim, and Shoot-on-the-Move.
 *   - Raw Pinpoint I2C glitches (0,0,0 / FAULT_BAD_READ repeats / jumps) are rejected by PoseGuard
 *     BEFORE entering AdaptiveEkf and BEFORE Pedro's Follower ever sees them.
 *   - Vision updates via feedVision(...) NEVER write back to Pinpoint over I2C (only explicit setPose
 *     writes to Pinpoint).
 *   - Guarded field velocity is rotated into the EKF heading frame (zeroed during PoseGuard LOST).
 *   - Toggle {@code ekfEnabled = false} at any time for clean A/B comparison against guarded Pinpoint.
 */
public class EkfLocalizer implements Localizer {
    /** Runtime A/B toggle: true = Collision-Aware Adaptive EKF; false = guarded Pinpoint only. */
    public static volatile boolean ekfEnabled = true;
    /** Opt-in flag allowing Limelight vision fusion during autonomous OpModes (default false). */
    public static volatile boolean allowInAuto = false;

    private final Localizer rawLocalizer;
    private final GoBildaPinpointDriver pinpoint; // nullable; cached status read only (no extra I2C call)
    private final PoseGuard poseGuard = new PoseGuard();
    private final AdaptiveEkf ekf = new AdaptiveEkf();

    private MotionState fusedState = MotionState.zero();
    private Pose lastRawPose = Pose.zero();
    private Velocity lastRawVelocity = Velocity.zero();
    private Pose lastGuardedPose = Pose.zero();
    private double lastGuardedVx = 0.0, lastGuardedVy = 0.0, lastGuardedOmega = 0.0;
    private boolean rewriteHappened = false;
    private PoseGuard.State stateBefore = PoseGuard.State.LOST;
    private PoseGuard.State stateAfter = PoseGuard.State.LOST;

    public EkfLocalizer(HardwareMap hardwareMap, PinpointConfig config) {
        this(new PinpointLocalizer(hardwareMap, config), findPinpoint(hardwareMap, config));
    }

    /** Injection constructor wrapping any Pedro Pathing 3 Localizer (e.g. PinpointLocalizer or mock). */
    public EkfLocalizer(Localizer delegate, GoBildaPinpointDriver pinpoint) {
        this.rawLocalizer = delegate;
        this.pinpoint = pinpoint;
        this.poseGuard.setField(LimelightPose.wallMinIn, LimelightPose.wallMaxIn);
        this.ekf.setAllowExternalReset(false);
        MotionState initState = delegate != null ? delegate.state() : null;
        if (initState != null && isFinitePose(initState.pose())) {
            this.fusedState = initState;
            this.lastRawPose = initState.pose();
            this.lastRawVelocity = initState.velocity() != null ? initState.velocity() : Velocity.zero();
            this.lastGuardedPose = initState.pose();
        }
    }

    private static GoBildaPinpointDriver findPinpoint(HardwareMap hardwareMap, PinpointConfig config) {
        if (hardwareMap == null || config == null) return null;
        try {
            return hardwareMap.tryGet(GoBildaPinpointDriver.class, config.name.get());
        } catch (RuntimeException e) {
            return null;
        }
    }

    private static boolean isFinitePose(Pose p) {
        return p != null && Double.isFinite(p.x()) && Double.isFinite(p.y()) && Double.isFinite(p.heading());
    }

    /** Optionally override field wall bounds used by PoseGuard (default 1.5..142.5 in). */
    public EkfLocalizer setFieldBounds(double wallMinIn, double wallMaxIn) {
        this.poseGuard.setField(wallMinIn, wallMaxIn);
        return this;
    }

    @Override
    public void update() {
        rawLocalizer.update();
        updateAfterRaw(System.nanoTime());
    }

    /** Deterministic timestamped update for offline / unit tests. */
    public void updateAt(long nowNs) {
        rawLocalizer.update();
        updateAfterRaw(nowNs);
    }

    private void updateAfterRaw(long nowNs) {
        MotionState rawState = rawLocalizer.state();
        Pose rawPose = (rawState != null && rawState.pose() != null) ? rawState.pose() : Pose.zero();
        Velocity rawVel = (rawState != null && rawState.velocity() != null) ? rawState.velocity() : Velocity.zero();
        lastRawPose = rawPose;
        lastRawVelocity = rawVel;

        boolean rawFinite = isFinitePose(rawPose);
        double rawVx = rawVel.vx;
        double rawVy = rawVel.vy;
        double rawOmega = rawVel.omega;

        Pose guardedPose;
        double gVx, gVy, gW;
        PoseGuard.State gState;
        rewriteHappened = false;
        stateBefore = poseGuard.state();

        if (PoseGuard.enabled) {
            GoBildaPinpointDriver.DeviceStatus ds = pinpoint != null ? pinpoint.getDeviceStatus() : null;
            int status = ds != null ? ds.ordinal() : PoseGuard.UNKNOWN;
            poseGuard.update(rawPose.x(), rawPose.y(), rawPose.heading(), rawVx, rawVy, rawOmega, status, nowNs);
            if (poseGuard.rewriteNeeded()) {
                rawLocalizer.setPose(new Pose(poseGuard.writtenX(), poseGuard.writtenY(), poseGuard.writtenH()));
                poseGuard.rewritten(nowNs);
                rewriteHappened = true;
            }
            gState = poseGuard.state();
            if (!poseGuard.has()) {
                guardedPose = rawFinite ? rawPose : lastGuardedPose;
                gVx = Double.isFinite(rawVx) ? rawVx : 0.0;
                gVy = Double.isFinite(rawVy) ? rawVy : 0.0;
                gW = Double.isFinite(rawOmega) ? rawOmega : 0.0;
            } else {
                guardedPose = (gState == PoseGuard.State.OK && rawFinite)
                        ? rawPose
                        : new Pose(poseGuard.x(), poseGuard.y(), poseGuard.h());
                if (gState == PoseGuard.State.LOST) {
                    gVx = 0.0;
                    gVy = 0.0;
                    gW = 0.0;
                } else {
                    gVx = Double.isFinite(poseGuard.vx()) ? poseGuard.vx() : 0.0;
                    gVy = Double.isFinite(poseGuard.vy()) ? poseGuard.vy() : 0.0;
                    gW = Double.isFinite(poseGuard.omega()) ? poseGuard.omega() : 0.0;
                }
            }
        } else {
            poseGuard.clear();
            guardedPose = rawFinite ? rawPose : lastGuardedPose;
            gVx = Double.isFinite(rawVx) ? rawVx : 0.0;
            gVy = Double.isFinite(rawVy) ? rawVy : 0.0;
            gW = Double.isFinite(rawOmega) ? rawOmega : 0.0;
            gState = PoseGuard.State.OK;
        }
        stateAfter = poseGuard.state();
        if (isFinitePose(guardedPose)) {
            lastGuardedPose = guardedPose;
        }
        lastGuardedVx = gVx;
        lastGuardedVy = gVy;
        lastGuardedOmega = gW;

        ekf.predict(nowNs / 1e9, lastGuardedPose.x(), lastGuardedPose.y(), lastGuardedPose.heading(),
                gVx, gVy, gW, gState);

        refreshFusedState();
    }

    /**
     * Feeds a fresh Limelight observation (from LimelightPose.lastEkfFrame()) into AdaptiveEkf.
     * Immediately updates state() without writing back to Pinpoint over I2C.
     */
    public boolean feedVision(LimelightPose.EkfFrame frame, long nowNs) {
        if (!ekfEnabled || frame == null || !frame.valid) return false;
        boolean accepted = ekf.updateVision(
                nowNs / 1e9,
                frame.nTags,
                frame.m3gTagCount,
                frame.staleMs,
                frame.captureMs,
                frame.targetingMs,
                frame.avgDistM,
                frame.maxEdgeFrac,
                frame.hasM3a,
                frame.m3aXIn,
                frame.m3aYIn,
                frame.m3aHdgRad,
                frame.hasM3gBasis,
                frame.tagFtcX,
                frame.tagFtcY,
                frame.meanFwdM,
                frame.meanLeftM,
                frame.ftcRotDeg,
                frame.fieldCenterIn,
                frame.wallMinIn,
                frame.wallMaxIn);
        if (accepted) {
            refreshFusedState();
        }
        return accepted;
    }

    private void refreshFusedState() {
        if (ekfEnabled && ekf.isInitialized()
                && Double.isFinite(ekf.x()) && Double.isFinite(ekf.y()) && Double.isFinite(ekf.headingRad())) {
            Pose p = new Pose(ekf.x(), ekf.y(), ekf.headingRad());
            double dth = AdaptiveEkf.wrapRad(ekf.headingRad() - lastGuardedPose.heading());
            double c = Math.cos(dth);
            double s = Math.sin(dth);
            double vx = c * lastGuardedVx - s * lastGuardedVy;
            double vy = s * lastGuardedVx + c * lastGuardedVy;
            fusedState = MotionState.ofVelocity(p, new Velocity(vx, vy, lastGuardedOmega));
        } else if (isFinitePose(lastGuardedPose)) {
            fusedState = MotionState.ofVelocity(lastGuardedPose, new Velocity(lastGuardedVx, lastGuardedVy, lastGuardedOmega));
        }
    }

    @Override
    public void setPose(Pose p) {
        setPoseAt(p, System.nanoTime());
    }

    public void setPoseAt(Pose p, long nowNs) {
        if (!isFinitePose(p)) return;
        rawLocalizer.setPose(p);
        poseGuard.reset(p.x(), p.y(), p.heading(), nowNs);
        ekf.resetPose(p.x(), p.y(), p.heading(), nowNs / 1e9);
        lastRawPose = p;
        lastGuardedPose = p;
        lastGuardedVx = 0.0;
        lastGuardedVy = 0.0;
        lastGuardedOmega = 0.0;
        fusedState = MotionState.ofVelocity(p, Velocity.zero());
    }

    @Override
    public MotionState state() {
        return fusedState;
    }

    @Override
    public void reset() {
        rawLocalizer.reset();
        poseGuard.clear();
        ekf.clear();
        lastRawPose = Pose.zero();
        lastRawVelocity = Velocity.zero();
        lastGuardedPose = Pose.zero();
        lastGuardedVx = 0.0;
        lastGuardedVy = 0.0;
        lastGuardedOmega = 0.0;
        rewriteHappened = false;
        stateBefore = PoseGuard.State.LOST;
        stateAfter = PoseGuard.State.LOST;
        fusedState = MotionState.zero();
    }

    @Override
    public Map<String, Object> debug() {
        Map<String, Object> m = new HashMap<>(Localizer.super.debug());
        m.put("ekfEnabled", ekfEnabled);
        m.put("allowInAuto", allowInAuto);
        m.put("guardState", poseGuard.state().name());
        m.put("ekfSigXyIn", ekf.sigmaXyIn());
        m.put("ekfSigHdgDeg", ekf.sigmaHeadingDeg());
        m.put("ekfAcc", ekf.updatesAccepted());
        m.put("ekfRej", ekf.updatesRejected());
        m.put("ekfCusum", ekf.cusumTriggers());
        return m;
    }

    public PoseGuard poseGuard() { return poseGuard; }
    public AdaptiveEkf ekf() { return ekf; }
    public Pose rawPose() { return lastRawPose; }
    public Velocity rawVelocity() { return lastRawVelocity; }

    public boolean consumeRewriteEvent() {
        boolean r = rewriteHappened;
        rewriteHappened = false;
        return r;
    }

    public PoseGuard.State lastStateBefore() { return stateBefore; }
    public PoseGuard.State lastStateAfter() { return stateAfter; }
    public boolean ekfActive() { return ekfEnabled && ekf.isInitialized(); }
}
