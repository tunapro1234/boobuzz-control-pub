package org.firstinspires.ftc.teamcode.tuning;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.aim.AimSolver;
import org.firstinspires.ftc.teamcode.aim.FieldGeom;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.aim.ShotTable;
import org.firstinspires.ftc.teamcode.auto.ActionSequence;
import org.firstinspires.ftc.teamcode.auto.ActionSequence.Step;
import org.firstinspires.ftc.teamcode.auto.AutoLocations;
import org.firstinspires.ftc.teamcode.auto.AutoLocations.Location;
import org.firstinspires.ftc.teamcode.auto.AutoLocations.ParkSlot;
import org.firstinspires.ftc.teamcode.auto.GardenRoute;
import org.firstinspires.ftc.teamcode.auto.PlayoffRoutines;
import org.firstinspires.ftc.teamcode.auto.RoutineBuilder;
import org.firstinspires.ftc.teamcode.auto.RoutineContext;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.Cell;
import org.firstinspires.ftc.teamcode.robot.Robot;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Pure-Java autonomous verification & movement tuning engine (zero FTC hardware dependency).
 *
 * <p>Runs identically on:
 * <ul>
 *   <li>Real robot via {@link org.firstinspires.ftc.teamcode.opmodes.test.AutoTunar} ("TEST 8 - Auto tunar")</li>
 *   <li>Real Pedro Pathing 3 2D physics simulation ({@code tools/oto/pedro_sim/autotunar_sim.sh})</li>
 *   <li>Desktop RobotDesk tests ({@code tools/robotdesk/run.sh})</li>
 * </ul>
 *
 * <p>Two complementary capabilities:
 * <ol>
 *   <li><b>Motion Benchmarks (BENCH_*)</b>: relative to wherever the robot sits (needs ~60x40 in clear space;
 *       put tape on the floor at robot corner). Every test returns to the start pose and scores forward, strafe,
 *       turn/pod-offset, square loop-closure, and curved lane-transition accuracy with automatic Pedro/Pinpoint hints.</li>
 *   <li><b>Field Route Verification (ROUTE_*)</b>: executes the exact {@link PlayoffRoutines} / park recipes in
 *       step-by-step dry-run (no shooting, aim-legality checked), continuous dry-run, or full live mode, logging
 *       per-step pose error, cross-track drift, HIVE clearance, and alliance-wall LEAVE gap.</li>
 * </ol>
 */
public final class AutoTunarCore {

    public enum TestId {
        BENCH_ALL("BENCH: TAM PAKET (Duz+Yan+Don+Kare+Yay)", false, "bench_all",
                "Acik alanda onunde 55 in, solunda 35 in yer ac; koseye bant koy."),
        BENCH_STRAIGHT("BENCH: DUZ 48\" (ileri-geri)", false, "bench_duz",
                "Onunde 55 in acik alan olsun; koseye bant koy."),
        BENCH_STRAFE("BENCH: YANA 24\" (sol-sag)", false, "bench_yan",
                "Solunda 35 in acik alan olsun; koseye bant koy."),
        BENCH_TURN("BENCH: DONUS 90/180 (heading + pod ofset)", false, "bench_donus",
                "Oldugu yerde doner (~24 in cap acik olsun); pod ofsetini olcer."),
        BENCH_SQUARE("BENCH: KARE 24x24\" (kapali devre)", false, "bench_kare",
                "Onunde 35 in, solunda 35 in acik alan olsun; banttan basla."),
        BENCH_CURVE("BENCH: YAY + DONUS (serit gecisi)", false, "bench_yay",
                "Onunde 35 in, solunda 35 in acik alan olsun; banttan basla."),
        ROUTE_PARK("ROTA: PARK + LEAVE (duvar mesafesi)", true, "rota_park",
                "AUTO_START: arka ittifak duvarinda, orta hizada."),
        ROUTE_SOLO_2TIP("ROTA: 1 SOLO 2 TIP", true, "rota_solo2",
                "GARDEN_START: arka 2. karo cizgisi, yan seyirci duvarinda."),
        ROUTE_SOLO_3TIP("ROTA: 2 SOLO 3 TIP", true, "rota_solo3",
                "GARDEN_START: arka 2. karo cizgisi, yan seyirci duvarinda."),
        ROUTE_PLAYOFF_SAG("ROTA: 3 PLAYOFF SAG (No-Cross)", true, "rota_sag",
                "GARDEN_START: arka 2. karo cizgisi, yan seyirci duvarinda."),
        ROUTE_PLAYOFF_SOL("ROTA: 4 PLAYOFF SOL (Destek)", true, "rota_sol",
                "LOW_HIVE_START: arka uzak duvarda (y=max), x=28 hizasi.");

        public final String label;
        public final boolean isFieldRoute;
        public final String fileSlug;
        public final String placementHint;

        TestId(String label, boolean isFieldRoute, String fileSlug, String placementHint) {
            this.label = label;
            this.isFieldRoute = isFieldRoute;
            this.fileSlug = fileSlug;
            this.placementHint = placementHint;
        }
    }

    public enum RunMode {
        STEP_DRY("ADIM-ADIM (ATISSIZ)", true, true),
        CONTINUOUS_DRY("KURU KOSU (ATISSIZ)", false, true),
        CONTINUOUS_LIVE("TAM KOSU (ATISLI)", false, false);

        public final String label;
        public final boolean stepByStep;
        public final boolean dryRun;

        RunMode(String label, boolean stepByStep, boolean dryRun) {
            this.label = label;
            this.stepByStep = stepByStep;
            this.dryRun = dryRun;
        }
    }

    public enum State { IDLE, RUNNING, PAUSED, DONE, ABORTED }

    public enum Verdict { PASS, WARN, FAIL }

    /** Pass / warn thresholds (inches and degrees). */
    public static final double PASS_XY_IN = 1.5;
    public static final double WARN_XY_IN = 3.0;
    public static final double PASS_HEADING_DEG = 4.0;
    public static final double WARN_HEADING_DEG = 8.0;
    public static final double PASS_TURN_DRIFT_IN = 1.25;
    public static final double WARN_TURN_DRIFT_IN = 2.5;
    public static final double MIN_SAFE_HIVE_IN = 1.5;
    public static final double FAIL_HIVE_IN = 0.5;
    public static final double MIN_PARK_WALL_GAP_IN = 2.0;

    /** Recorded metrics for one completed step. */
    public static final class StepReport {
        public final int stepNumber; // 1-based
        public final String name;
        public final double durationSec;
        public final boolean timedOut;
        public final boolean isDrive;
        public final boolean isTurnOnly;
        public final double tgtX, tgtY, tgtHDeg;
        public final double endX, endY, endHDeg;
        public final double errXYIn;
        public final double errHDeg;
        public final double maxCrossIn;
        public final double maxHeadErrDeg;
        public final double maxPivotDriftIn;
        public final double peakSpeedIps;
        public final double minHiveIn;
        public final double endAllianceWallGapIn;
        public final String note;
        public final Verdict verdict;

        public StepReport(int stepNumber, String name, double durationSec, boolean timedOut,
                          boolean isDrive, boolean isTurnOnly,
                          double tgtX, double tgtY, double tgtHDeg,
                          double endX, double endY, double endHDeg,
                          double errXYIn, double errHDeg, double maxCrossIn,
                          double maxHeadErrDeg, double maxPivotDriftIn, double peakSpeedIps,
                          double minHiveIn, double endAllianceWallGapIn,
                          String note, Verdict verdict) {
            this.stepNumber = stepNumber;
            this.name = name;
            this.durationSec = durationSec;
            this.timedOut = timedOut;
            this.isDrive = isDrive;
            this.isTurnOnly = isTurnOnly;
            this.tgtX = tgtX;
            this.tgtY = tgtY;
            this.tgtHDeg = tgtHDeg;
            this.endX = endX;
            this.endY = endY;
            this.endHDeg = endHDeg;
            this.errXYIn = errXYIn;
            this.errHDeg = errHDeg;
            this.maxCrossIn = maxCrossIn;
            this.maxHeadErrDeg = maxHeadErrDeg;
            this.maxPivotDriftIn = maxPivotDriftIn;
            this.peakSpeedIps = peakSpeedIps;
            this.minHiveIn = minHiveIn;
            this.endAllianceWallGapIn = endAllianceWallGapIn;
            this.note = note == null ? "" : note;
            this.verdict = verdict;
        }

        public String oneLine() {
            if (!isDrive) {
                return String.format(Locale.US, "%d) %s [%s] %.2fs %s",
                        stepNumber, name, verdict, durationSec, note);
            }
            String extra = "";
            if (isTurnOnly) {
                extra = String.format(Locale.US, " pivot=%.2f\"", maxPivotDriftIn);
            } else if (!Double.isNaN(maxCrossIn)) {
                extra = String.format(Locale.US, " sapma=%.2f\"", maxCrossIn);
            }
            if (!Double.isNaN(minHiveIn) && minHiveIn < 30.0) {
                extra += String.format(Locale.US, " HIVE=%.1f\"", minHiveIn);
            }
            if (!note.isEmpty()) {
                extra += " | " + note;
            }
            return String.format(Locale.US, "%d) %s [%s] %.2fs err=%.2f\"/%.1fd%s%s",
                    stepNumber, name, verdict, durationSec, errXYIn, errHDeg, extra,
                    timedOut ? " TIMEOUT" : "");
        }
    }

    /** High-rate trace sample for CSV export. */
    public static final class Sample {
        public final double tSec;
        public final int stepIdx;
        public final String stepName;
        public final double tgtX, tgtY, tgtHDeg;
        public final double x, y, hDeg;
        public final double errXY, errH, crossIn, speedIps, hiveCl, wallGap;

        public Sample(double tSec, int stepIdx, String stepName,
                      double tgtX, double tgtY, double tgtHDeg,
                      double x, double y, double hDeg,
                      double errXY, double errH, double crossIn,
                      double speedIps, double hiveCl, double wallGap) {
            this.tSec = tSec;
            this.stepIdx = stepIdx;
            this.stepName = stepName;
            this.tgtX = tgtX;
            this.tgtY = tgtY;
            this.tgtHDeg = tgtHDeg;
            this.x = x;
            this.y = y;
            this.hDeg = hDeg;
            this.errXY = errXY;
            this.errH = errH;
            this.crossIn = crossIn;
            this.speedIps = speedIps;
            this.hiveCl = hiveCl;
            this.wallGap = wallGap;
        }
    }

    /**
     * Decorator over {@link RoutineContext} that replaces shooting & intake with quiet dry-run aim-legality checks
     * while executing the exact real driving paths unchanged.
     */
    public static final class DryRunContext implements RoutineContext {
        private static final double DRY_SHOOT_HOLD_SEC = 0.35;
        private final RoutineContext delegate;
        private int dryVolleyTicks = 0;
        private double dryVolleyElapsed = 0.0;
        private String lastAimNote = "";
        private boolean lastAimOk = true;
        private boolean hadVolleyInStep = false;

        public DryRunContext(RoutineContext delegate) {
            this.delegate = delegate;
        }

        public void resetStepNotes() {
            lastAimNote = "";
            lastAimOk = true;
            hadVolleyInStep = false;
        }

        public boolean hadVolleyInStep() { return hadVolleyInStep; }
        public boolean lastAimOk() { return lastAimOk; }
        public String lastAimNote() { return lastAimNote; }

        @Override public Alliance alliance() { return delegate.alliance(); }
        @Override public Pose pose() { return delegate.pose(); }
        @Override public double speedInPerSec() { return delegate.speedInPerSec(); }
        @Override public void follow(Path path) { delegate.follow(path); }
        @Override public void hold(Pose pose) { delegate.hold(pose); }
        @Override public void manual(DrivePowers powers) { delegate.manual(powers); }
        @Override public boolean isFollowerBusy() { return delegate.isFollowerBusy(); }
        @Override public boolean isFollowerManual() { return delegate.isFollowerManual(); }
        @Override public double baseDriveScale() { return delegate.baseDriveScale(); }
        @Override public void setDriveScale(double scale) { delegate.setDriveScale(scale); }
        @Override public void intakePower(double power) { delegate.intakeStop(); }
        @Override public void intakeStop() { delegate.intakeStop(); }
        @Override public void flowerIntake(boolean open) { delegate.flowerIntake(open); }
        @Override public void prepareShot(Cell cell, Pose shotPose) { delegate.idleShooter(); }
        @Override public void idleShooter() { delegate.idleShooter(); }
        @Override public void stopFire() { delegate.stopFire(); }
        @Override public void log(String event) { delegate.log(event); }

        @Override
        public void volleyBegin(int balls, boolean stopWhenEmpty, Cell cell) {
            hadVolleyInStep = true;
            dryVolleyTicks = 0;
            dryVolleyElapsed = 0.0;
            Pose p = delegate.pose();
            delegate.hold(p);
            delegate.idleShooter();
            Alliance al = delegate.alliance();
            Cell c = cell != null ? cell : Robot.cellForY(p.y());
            double[] tp = AimSolver.turretPos(p);
            double[] tg = FieldTargets.get(al, c);
            double dist = Math.hypot(tg[0] - tp[0], tg[1] - tp[1]);
            double appDeg = FieldTargets.approachDeg(al, c, tp[0], tp[1]);
            boolean noShoot = Math.abs(p.y() - Robot.fieldMidY) < Robot.noShootHalfWidthIn;
            boolean badAngle = Math.abs(appDeg) > FieldTargets.maxApproachDeg;
            boolean clamped = ShotTable.lookup(dist).clamped;
            lastAimOk = !noShoot && !badAngle && !clamped;
            StringBuilder note = new StringBuilder();
            note.append(String.format(Locale.US, "KURU ATIS %s d=%.1f\" aci=%+.0fd", c, dist, appDeg));
            if (noShoot) note.append(" ORTA-BANT!");
            if (badAngle) note.append(" ACI-DISI!");
            if (clamped) note.append(" TABLO-DISI!");
            if (lastAimOk) note.append(" OK");
            lastAimNote = note.toString();
            delegate.log("dry_volley:" + lastAimNote);
        }

        @Override
        public boolean volleyStep(double shootSec) {
            dryVolleyTicks++;
            dryVolleyElapsed += 0.02; // conservative nominal step; real wall-clock also guarded by sequence
            return dryVolleyElapsed >= DRY_SHOOT_HOLD_SEC || dryVolleyTicks >= 18;
        }
    }

    // ---- session state
    private final RoutineContext rawCtx;
    private DryRunContext dryCtx = null;
    private RoutineContext activeCtx = null;

    private TestId test = TestId.BENCH_ALL;
    private RunMode mode = RunMode.CONTINUOUS_DRY;
    private ParkSlot parkSlot = ParkSlot.ALT;
    private State state = State.IDLE;

    private ActionSequence sequence = null;
    private Pose originPose = null;
    private double runStartSec = 0.0;
    private double lastSampleSec = -1e9;
    private double samplePeriodSec = 0.05; // 20 Hz trace

    // active step tracking
    private int trackedStepIdx = -1;
    private String trackedStepName = "";
    private boolean trackedIsDrive = false;
    private Pose stepStartPose = null;
    private double stepStartT = 0.0;
    private double[] stepTargetXYH = null;
    private double stepMaxCross = 0.0;
    private double stepMaxHeadErr = 0.0;
    private double stepMaxPivotDrift = 0.0;
    private double stepPeakSpeed = 0.0;
    private double stepMinHive = Double.POSITIVE_INFINITY;

    private final List<StepReport> reports = new ArrayList<>();
    private final List<Sample> samples = new ArrayList<>();
    private double returnErrXYIn = Double.NaN;
    private double returnErrHDeg = Double.NaN;
    private String abortReason = "";

    public AutoTunarCore(RoutineContext ctx) {
        if (ctx == null) throw new IllegalArgumentException("RoutineContext cannot be null");
        this.rawCtx = ctx;
    }

    public void setSamplePeriodSec(double sec) {
        this.samplePeriodSec = Math.max(0.01, sec);
    }

    /** Recommended field start location for a field route (null for relative benchmarks). */
    public static Location fieldStartFor(TestId test) {
        switch (test) {
            case ROUTE_PARK:
                return AutoLocations.autoStart();
            case ROUTE_SOLO_2TIP:
            case ROUTE_SOLO_3TIP:
            case ROUTE_PLAYOFF_SAG:
                return AutoLocations.gardenStart();
            case ROUTE_PLAYOFF_SOL:
                return AutoLocations.lowHiveStart();
            default:
                return null;
        }
    }

    /** Start pose in field coordinates for {@code test} and {@code alliance}, or {@code currentPose} for relative benchmarks. */
    public static Pose startPoseFor(TestId test, Alliance alliance, Pose currentPose) {
        Location loc = fieldStartFor(test);
        return loc != null ? loc.poseFor(alliance) : (currentPose != null ? currentPose : new Pose(0, 0, 0));
    }

    /** Begin a new AutoTunar session. */
    public void start(TestId test, RunMode mode, ParkSlot parkSlot, double nowSec) {
        this.test = test != null ? test : TestId.BENCH_ALL;
        // Benchmarks are always dry-run (pure drive verification).
        this.mode = (!this.test.isFieldRoute && mode == RunMode.CONTINUOUS_LIVE)
                ? RunMode.CONTINUOUS_DRY
                : (mode != null ? mode : RunMode.CONTINUOUS_DRY);
        this.parkSlot = parkSlot != null ? parkSlot : ParkSlot.ALT;
        this.reports.clear();
        this.samples.clear();
        this.returnErrXYIn = Double.NaN;
        this.returnErrHDeg = Double.NaN;
        this.abortReason = "";
        this.trackedStepIdx = -1;
        this.stepTargetXYH = null;
        this.runStartSec = nowSec;
        this.lastSampleSec = -1e9;

        this.originPose = rawCtx.pose();
        if (this.mode.dryRun) {
            this.dryCtx = new DryRunContext(rawCtx);
            this.activeCtx = this.dryCtx;
        } else {
            this.dryCtx = null;
            this.activeCtx = rawCtx;
        }

        this.sequence = buildSequence(this.test, this.parkSlot, this.originPose, this.activeCtx);
        this.sequence.setStepPause(this.mode.stepByStep);
        this.sequence.start(nowSec);

        if (this.sequence.isEmpty()) {
            this.state = State.DONE;
        } else if (this.sequence.isPausedBetweenSteps()) {
            this.state = State.PAUSED;
            activeCtx.hold(activeCtx.pose());
        } else {
            this.state = State.RUNNING;
            beginTrackingStep(nowSec);
        }
    }

    /** Advance one step when paused in step-by-step mode. */
    public boolean nextStep(double nowSec) {
        if (state != State.PAUSED || sequence == null || !sequence.isPausedBetweenSteps()) return false;
        if (dryCtx != null) dryCtx.resetStepNotes();
        sequence.advanceStep(nowSec);
        state = State.RUNNING;
        beginTrackingStep(nowSec);
        return true;
    }

    /** Switch from step-by-step pause into continuous run for the remaining steps. */
    public boolean runRemainingContinuous(double nowSec) {
        if (sequence == null || (state != State.PAUSED && state != State.RUNNING)) return false;
        sequence.setStepPause(false);
        if (state == State.PAUSED && sequence.isPausedBetweenSteps()) {
            if (dryCtx != null) dryCtx.resetStepNotes();
            sequence.advanceStep(nowSec);
            state = State.RUNNING;
            beginTrackingStep(nowSec);
        }
        return true;
    }

    /** Immediately abort the active test and safely stop motors/subsystems. */
    public void abort(String reason, double nowSec) {
        if (state != State.RUNNING && state != State.PAUSED) return;
        this.abortReason = (reason == null || reason.isEmpty()) ? "kullanici" : reason;
        if (sequence != null) {
            sequence.cancel(this.abortReason);
        }
        rawCtx.manual(new DrivePowers(0, 0, 0));
        rawCtx.intakeStop();
        rawCtx.idleShooter();
        computeClosureIfApplicable();
        this.state = State.ABORTED;
    }

    /** Call every loop while RUNNING or PAUSED. */
    public State update(double nowSec) {
        if (state != State.RUNNING || sequence == null) return state;

        int beforeIdx = sequence.currentStepIndex();
        if (beforeIdx != trackedStepIdx && sequence.isRunning() && !sequence.isPausedBetweenSteps()) {
            beginTrackingStep(nowSec);
        }

        // Sample telemetry during the active step
        updateActiveStepMetrics(nowSec);

        sequence.update(nowSec);

        int afterIdx = sequence.currentStepIndex();
        boolean finishedStep = (afterIdx != beforeIdx) || sequence.isDone() || sequence.isPausedBetweenSteps();
        if (finishedStep && trackedStepIdx == beforeIdx && beforeIdx >= 0) {
            finalizeTrackedStep(nowSec, sequence.lastStepTimedOut());
            trackedStepIdx = -1;
        }

        if (sequence.isDone()) {
            computeClosureIfApplicable();
            rawCtx.hold(rawCtx.pose());
            state = State.DONE;
        } else if (sequence.isPausedBetweenSteps()) {
            rawCtx.hold(rawCtx.pose());
            state = State.PAUSED;
        } else if (afterIdx != beforeIdx) {
            if (dryCtx != null) dryCtx.resetStepNotes();
            beginTrackingStep(nowSec);
        }
        return state;
    }

    // ---- builders

    private static ActionSequence buildSequence(TestId test, ParkSlot parkSlot, Pose origin, RoutineContext ctx) {
        RoutineBuilder b = RoutineBuilder.create(ctx);
        switch (test) {
            case BENCH_STRAIGHT:
                appendBenchStraight(b, origin);
                break;
            case BENCH_STRAFE:
                appendBenchStrafe(b, origin);
                break;
            case BENCH_TURN:
                appendBenchTurn(b, origin);
                break;
            case BENCH_SQUARE:
                appendBenchSquare(b, origin);
                break;
            case BENCH_CURVE:
                appendBenchCurve(b, origin);
                break;
            case BENCH_ALL:
                appendBenchStraight(b, origin);
                appendBenchStrafe(b, origin);
                appendBenchTurn(b, origin);
                appendBenchSquare(b, origin);
                appendBenchCurve(b, origin);
                break;
            case ROUTE_PARK:
                Location start = AutoLocations.autoStart();
                b.setInitialTarget(start);
                b.driveForward(16.0, 0.75);
                Location pk = AutoLocations.park(parkSlot == ParkSlot.YOK ? ParkSlot.ALT : parkSlot);
                b.goTo(pk).slowLast(10.0, 0.45).withHiveGuard();
                break;
            case ROUTE_SOLO_2TIP:
                b.setInitialTarget(AutoLocations.gardenStart());
                b.then(PlayoffRoutines.soloTwoTip(false, parkSlot));
                break;
            case ROUTE_SOLO_3TIP:
                b.setInitialTarget(AutoLocations.gardenStart());
                b.then(PlayoffRoutines.soloThreeTip(parkSlot));
                break;
            case ROUTE_PLAYOFF_SAG:
                b.setInitialTarget(AutoLocations.gardenStart());
                b.then(PlayoffRoutines.playoffRightThreeTip(0.0, false, parkSlot));
                break;
            case ROUTE_PLAYOFF_SOL:
                b.setInitialTarget(AutoLocations.lowHiveStart());
                b.then(PlayoffRoutines.playoffLeftSupport(0.0, parkSlot));
                break;
        }
        return b.build();
    }

    /** Convert an offset (fwd, left, dHeadingDeg) in the origin pose frame into a RED-frame Location for ctx.alliance(). */
    private static Location relLoc(RoutineContext ctx, Pose origin, String name, double fwdIn, double leftIn, double dHeadDeg) {
        double co = Math.cos(origin.heading()), si = Math.sin(origin.heading());
        double fx = origin.x() + fwdIn * co - leftIn * si;
        double fy = origin.y() + fwdIn * si + leftIn * co;
        double fh = origin.heading() + Math.toRadians(dHeadDeg);
        return Location.fromFieldPose(name, ctx.alliance(), new Pose(fx, fy, fh));
    }

    private static void appendBenchStraight(RoutineBuilder b, Pose origin) {
        RoutineContext ctx = b.context();
        b.goTo(relLoc(ctx, origin, "DUZ +48\"", 48.0, 0.0, 0.0)).headingConstant()
                .waitSec(0.25)
                .goTo(relLoc(ctx, origin, "DUZ GERI 0\"", 0.0, 0.0, 0.0)).headingConstant()
                .waitSec(0.25);
    }

    private static void appendBenchStrafe(RoutineBuilder b, Pose origin) {
        RoutineContext ctx = b.context();
        b.goTo(relLoc(ctx, origin, "YANA +24\"", 0.0, 24.0, 0.0)).headingConstant()
                .waitSec(0.25)
                .goTo(relLoc(ctx, origin, "YANA GERI 0\"", 0.0, 0.0, 0.0)).headingConstant()
                .waitSec(0.25);
    }

    private static void appendBenchTurn(RoutineBuilder b, Pose origin) {
        RoutineContext ctx = b.context();
        b.goTo(relLoc(ctx, origin, "DON +90d", 0.0, 0.0, 90.0))
                .waitSec(0.20)
                .goTo(relLoc(ctx, origin, "DON -90d", 0.0, 0.0, -90.0))
                .waitSec(0.20)
                .goTo(relLoc(ctx, origin, "DON 180d", 0.0, 0.0, 180.0))
                .waitSec(0.20)
                .goTo(relLoc(ctx, origin, "DON 0d", 0.0, 0.0, 0.0))
                .waitSec(0.20);
    }

    private static void appendBenchSquare(RoutineBuilder b, Pose origin) {
        RoutineContext ctx = b.context();
        b.goTo(relLoc(ctx, origin, "KARE 1 (24,0)", 24.0, 0.0, 0.0)).headingConstant()
                .waitSec(0.20)
                .goTo(relLoc(ctx, origin, "KARE 2 (24,24)", 24.0, 24.0, 0.0)).headingConstant()
                .waitSec(0.20)
                .goTo(relLoc(ctx, origin, "KARE 3 (0,24)", 0.0, 24.0, 0.0)).headingConstant()
                .waitSec(0.20)
                .goTo(relLoc(ctx, origin, "KARE 4 (0,0)", 0.0, 0.0, 0.0)).headingConstant()
                .waitSec(0.20);
    }

    private static void appendBenchCurve(RoutineBuilder b, Pose origin) {
        RoutineContext ctx = b.context();
        Location ctrl = relLoc(ctx, origin, "YAY_CTRL", 18.0, 0.0, 0.0);
        b.goTo(relLoc(ctx, origin, "YAY +90d", 24.0, 20.0, 90.0), ctrl).headingLinear(0.8)
                .waitSec(0.25)
                .goTo(relLoc(ctx, origin, "YAY GERI 0d", 0.0, 0.0, 0.0), ctrl).headingLinear(0.8)
                .waitSec(0.25);
    }

    // ---- per-step tracking

    private void beginTrackingStep(double nowSec) {
        if (sequence == null || !sequence.isRunning()) return;
        Step st = sequence.currentStep();
        trackedStepIdx = sequence.currentStepIndex();
        trackedStepName = st != null ? st.name : "";
        trackedIsDrive = st != null && (st.claims & ActionSequence.DRIVE) != 0;
        stepStartPose = rawCtx.pose();
        stepStartT = nowSec;
        stepTargetXYH = (st != null && st.targetXYH != null) ? st.targetXYH.get() : null;
        stepMaxCross = 0.0;
        stepMaxHeadErr = 0.0;
        stepMaxPivotDrift = 0.0;
        stepPeakSpeed = 0.0;
        stepMinHive = Double.POSITIVE_INFINITY;
    }

    private void updateActiveStepMetrics(double nowSec) {
        if (trackedStepIdx < 0 || sequence == null) return;
        Step st = sequence.currentStep();
        if (stepTargetXYH == null && st != null && st.targetXYH != null) {
            stepTargetXYH = st.targetXYH.get();
        }
        Pose p = rawCtx.pose();
        double spd = rawCtx.speedInPerSec();
        if (spd > stepPeakSpeed) stepPeakSpeed = spd;

        double hiveCl = Double.NaN;
        double wallGap = Double.NaN;
        if (test.isFieldRoute) {
            double[] red = GardenRoute.toRed(rawCtx.alliance(), p);
            hiveCl = GardenRoute.hiveClearance(red[0], red[1], red[2]);
            if (hiveCl < stepMinHive) stepMinHive = hiveCl;
            wallGap = allianceWallGapIn(rawCtx.alliance(), p);
        }

        double errXY = Double.NaN, errH = Double.NaN, cross = Double.NaN;
        double tgtX = Double.NaN, tgtY = Double.NaN, tgtH = Double.NaN;
        if (stepTargetXYH != null) {
            tgtX = stepTargetXYH[0];
            tgtY = stepTargetXYH[1];
            tgtH = stepTargetXYH[2];
            errXY = Math.hypot(tgtX - p.x(), tgtY - p.y());
            errH = Math.abs(wrap180Deg(tgtH - Math.toDegrees(p.heading())));
            double segLen = Math.hypot(tgtX - stepStartPose.x(), tgtY - stepStartPose.y());
            if (segLen < 0.5) {
                double pivot = Math.hypot(p.x() - stepStartPose.x(), p.y() - stepStartPose.y());
                if (pivot > stepMaxPivotDrift) stepMaxPivotDrift = pivot;
                cross = pivot;
            } else {
                cross = crossTrackError(stepStartPose.x(), stepStartPose.y(), tgtX, tgtY, p.x(), p.y());
                if (cross > stepMaxCross) stepMaxCross = cross;
            }
            if (errH > stepMaxHeadErr) stepMaxHeadErr = errH;
        }

        if (nowSec - lastSampleSec >= samplePeriodSec) {
            lastSampleSec = nowSec;
            samples.add(new Sample(
                    nowSec - runStartSec, trackedStepIdx + 1, trackedStepName,
                    tgtX, tgtY, tgtH,
                    p.x(), p.y(), Math.toDegrees(p.heading()),
                    errXY, errH, cross, spd, hiveCl, wallGap
            ));
        }
    }

    private void finalizeTrackedStep(double nowSec, boolean timedOut) {
        Pose end = rawCtx.pose();
        double dur = Math.max(0.0, nowSec - stepStartT);
        double endWallGap = test.isFieldRoute ? allianceWallGapIn(rawCtx.alliance(), end) : Double.NaN;
        double minHive = Double.isInfinite(stepMinHive) ? Double.NaN : stepMinHive;

        if (!trackedIsDrive || stepTargetXYH == null) {
            String note = "";
            Verdict v = timedOut ? Verdict.WARN : Verdict.PASS;
            if (dryCtx != null && dryCtx.hadVolleyInStep()) {
                note = dryCtx.lastAimNote();
                v = dryCtx.lastAimOk() ? Verdict.PASS : Verdict.FAIL;
            }
            reports.add(new StepReport(
                    trackedStepIdx + 1, trackedStepName, dur, timedOut,
                    false, false,
                    Double.NaN, Double.NaN, Double.NaN,
                    end.x(), end.y(), Math.toDegrees(end.heading()),
                    Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                    stepPeakSpeed, minHive, endWallGap, note, v
            ));
            return;
        }

        double tgtX = stepTargetXYH[0], tgtY = stepTargetXYH[1], tgtH = stepTargetXYH[2];
        double errXY = Math.hypot(tgtX - end.x(), tgtY - end.y());
        double errH = Math.abs(wrap180Deg(tgtH - Math.toDegrees(end.heading())));
        double segLen = Math.hypot(tgtX - stepStartPose.x(), tgtY - stepStartPose.y());
        boolean isTurnOnly = segLen < 0.5;
        boolean isParkStep = trackedStepName.toUpperCase(Locale.US).contains("PARK")
                && !trackedStepName.toUpperCase(Locale.US).contains("SERIT");
        boolean isCurve = trackedStepName.toLowerCase(Locale.US).contains("curve")
                || trackedStepName.toUpperCase(Locale.US).contains("YAY");

        Verdict v = Verdict.PASS;
        StringBuilder note = new StringBuilder();

        if (timedOut) {
            v = Verdict.FAIL;
            note.append("ZAMAN-ASIMI ");
        }
        if (errXY > WARN_XY_IN || errH > WARN_HEADING_DEG) {
            v = Verdict.FAIL;
        } else if ((errXY > PASS_XY_IN || errH > PASS_HEADING_DEG) && v == Verdict.PASS) {
            v = Verdict.WARN;
        }
        if (isTurnOnly) {
            if (stepMaxPivotDrift > WARN_TURN_DRIFT_IN) {
                v = Verdict.FAIL;
                note.append("POD-OFSET? ");
            } else if (stepMaxPivotDrift > PASS_TURN_DRIFT_IN && v == Verdict.PASS) {
                v = Verdict.WARN;
                note.append("pivot-kayma ");
            }
        }
        if (!Double.isNaN(minHive)) {
            if (minHive < FAIL_HIVE_IN) {
                v = Verdict.FAIL;
                note.append(String.format(Locale.US, "HIVE-CARPMA(%.1f\") ", minHive));
            } else if (minHive < MIN_SAFE_HIVE_IN && v == Verdict.PASS) {
                v = Verdict.WARN;
                note.append(String.format(Locale.US, "HIVE-YAKIN(%.1f\") ", minHive));
            }
        }
        if (isParkStep && !Double.isNaN(endWallGap)) {
            note.append(String.format(Locale.US, "duvar=%.1f\" ", endWallGap));
            if (endWallGap < MIN_PARK_WALL_GAP_IN) {
                v = Verdict.FAIL;
                note.append("LEAVE-RISK! ");
            }
        }

        reports.add(new StepReport(
                trackedStepIdx + 1, trackedStepName, dur, timedOut,
                true, isTurnOnly,
                tgtX, tgtY, tgtH,
                end.x(), end.y(), Math.toDegrees(end.heading()),
                errXY, errH, isCurve ? Double.NaN : stepMaxCross,
                stepMaxHeadErr, stepMaxPivotDrift, stepPeakSpeed,
                minHive, endWallGap, note.toString().trim(), v
        ));
    }

    private void computeClosureIfApplicable() {
        if (!test.isFieldRoute && originPose != null) {
            Pose end = rawCtx.pose();
            returnErrXYIn = Math.hypot(end.x() - originPose.x(), end.y() - originPose.y());
            returnErrHDeg = Math.abs(wrap180Deg(Math.toDegrees(end.heading() - originPose.heading())));
        }
    }

    // ---- diagnostics & reports

    public Verdict overallVerdict() {
        if (state == State.ABORTED) return Verdict.FAIL;
        Verdict out = Verdict.PASS;
        for (StepReport r : reports) {
            if (r.verdict == Verdict.FAIL) return Verdict.FAIL;
            if (r.verdict == Verdict.WARN) out = Verdict.WARN;
        }
        if (!Double.isNaN(returnErrXYIn)) {
            if (returnErrXYIn > WARN_XY_IN || returnErrHDeg > WARN_HEADING_DEG) return Verdict.FAIL;
            if ((returnErrXYIn > PASS_XY_IN || returnErrHDeg > PASS_HEADING_DEG) && out == Verdict.PASS) out = Verdict.WARN;
        }
        return out;
    }

    public int countByVerdict(Verdict v) {
        int n = 0;
        for (StepReport r : reports) if (r.verdict == v) n++;
        return n;
    }

    /** Automatic Turkish tuning recommendations based on measured symptoms. */
    public List<String> diagnosisLines() {
        List<String> out = new ArrayList<>();
        double maxStraightErr = 0.0, maxStrafeCross = 0.0, maxStrafeErr = 0.0;
        double maxTurnErr = 0.0, maxPivotDrift = 0.0;
        double minHiveSeen = Double.POSITIVE_INFINITY;
        double minParkWall = Double.POSITIVE_INFINITY;
        int timeouts = 0;
        int badAims = 0;

        for (StepReport r : reports) {
            if (r.timedOut) timeouts++;
            if (!r.isDrive && r.verdict == Verdict.FAIL) badAims++;
            if (!r.isDrive) continue;
            String up = r.name.toUpperCase(Locale.US);
            if (up.contains("DUZ") || up.contains("FWD") || up.contains("KARE 1") || up.contains("KARE 3")) {
                maxStraightErr = Math.max(maxStraightErr, r.errXYIn);
            }
            if (up.contains("YANA") || up.contains("STRAFE") || up.contains("KARE 2") || up.contains("KARE 4")) {
                maxStrafeErr = Math.max(maxStrafeErr, r.errXYIn);
                if (!Double.isNaN(r.maxCrossIn)) maxStrafeCross = Math.max(maxStrafeCross, r.maxCrossIn);
            }
            if (r.isTurnOnly) {
                maxTurnErr = Math.max(maxTurnErr, r.errHDeg);
                maxPivotDrift = Math.max(maxPivotDrift, r.maxPivotDriftIn);
            } else {
                maxTurnErr = Math.max(maxTurnErr, r.errHDeg);
            }
            if (!Double.isNaN(r.minHiveIn)) minHiveSeen = Math.min(minHiveSeen, r.minHiveIn);
            if (up.contains("PARK") && !up.contains("SERIT") && !Double.isNaN(r.endAllianceWallGapIn)) {
                minParkWall = Math.min(minParkWall, r.endAllianceWallGapIn);
            }
        }

        if (timeouts > 0) {
            out.add(String.format(Locale.US, "ONERI: %d adimda ZAMAN ASIMI -> hiz limitini artir veya surtunme/teker kontrol et.", timeouts));
        }
        if (maxPivotDrift > PASS_TURN_DRIFT_IN) {
            out.add(String.format(Locale.US, "ONERI: Donuste XY kaymasi %.2f\" -> Pinpoint xPodOffset / yPodOffset kontrol et.", maxPivotDrift));
        }
        if (maxStraightErr > PASS_XY_IN) {
            out.add(String.format(Locale.US, "ONERI: Ileri hata %.2f\" -> PedroSettings.forwardTranslational / brake kontrol et.", maxStraightErr));
        }
        if (maxStrafeErr > PASS_XY_IN || maxStrafeCross > 2.0) {
            out.add(String.format(Locale.US, "ONERI: Yana hata %.2f\" (sapma %.2f\") -> strafeTranslational / mekanum tutusu kontrol et.",
                    maxStrafeErr, maxStrafeCross));
        }
        if (maxTurnErr > PASS_HEADING_DEG) {
            out.add(String.format(Locale.US, "ONERI: Yon hatasi %.1f deg -> PedroSettings.headingKP / headingBrake kontrol et.", maxTurnErr));
        }
        if (minHiveSeen < MIN_SAFE_HIVE_IN) {
            out.add(String.format(Locale.US, "ONERI: HIVE'a cok yaklasti (%.2f\") -> GardenRoute.laneX veya hiz limitini dusur.", minHiveSeen));
        }
        if (minParkWall < MIN_PARK_WALL_GAP_IN) {
            out.add(String.format(Locale.US, "ONERI: PARK duvara cok yakin (%.2f\" < 2.0\") -> LEAVE (+3) yanabilir! parkBackGapIn artir.", minParkWall));
        }
        if (badAims > 0) {
            out.add(String.format(Locale.US, "ONERI: %d atis noktasi tablo/aci disinda -> safeShot / shotGX-GY kontrol et.", badAims));
        }
        if (!test.isFieldRoute && !Double.isNaN(returnErrXYIn)) {
            out.add(String.format(Locale.US, "BANT KONTROL: Pinpoint donus hatasi %.2f\" / %.1fd. Robot fiziksel banttan >1.5\" uzaktaysa Pinpoint olcek/kayma var!",
                    returnErrXYIn, returnErrHDeg));
        }
        if (out.isEmpty() || (overallVerdict() == Verdict.PASS && out.size() == (test.isFieldRoute ? 0 : 1))) {
            out.add("SONUC: TUM HAREKETLER PASS — hizi bir kademe artirip tekrar deneyebilirsin.");
        }
        return out;
    }

    public static String csvHeader() {
        return "t_s,step_idx,step_name,tgt_x,tgt_y,tgt_h,x,y,h,err_xy,err_h,cross_in,speed_ips,hive_cl,wall_gap";
    }

    public String csvBody() {
        StringBuilder sb = new StringBuilder();
        sb.append(csvHeader()).append('\n');
        for (Sample s : samples) {
            sb.append(String.format(Locale.US,
                    "%.3f,%d,\"%s\",%s,%s,%s,%.2f,%.2f,%.1f,%s,%s,%s,%.1f,%s,%s\n",
                    s.tSec, s.stepIdx, s.stepName.replace('"', '\''),
                    fmtOpt(s.tgtX, "%.2f"), fmtOpt(s.tgtY, "%.2f"), fmtOpt(s.tgtHDeg, "%.1f"),
                    s.x, s.y, s.hDeg,
                    fmtOpt(s.errXY, "%.2f"), fmtOpt(s.errH, "%.1f"), fmtOpt(s.crossIn, "%.2f"),
                    s.speedIps, fmtOpt(s.hiveCl, "%.2f"), fmtOpt(s.wallGap, "%.2f")));
        }
        return sb.toString();
    }

    public String summaryText() {
        StringBuilder sb = new StringBuilder();
        sb.append("AUTO TUNAR OZET\n");
        sb.append("Test   : ").append(test.label).append('\n');
        sb.append("Mod    : ").append(mode.label).append('\n');
        sb.append("Ittifak: ").append(rawCtx.alliance().label).append(" | Hiz: ")
                .append(String.format(Locale.US, "%.0f%%", rawCtx.baseDriveScale() * 100.0)).append('\n');
        sb.append("Durum  : ").append(state).append(" | Genel: ").append(overallVerdict())
                .append(String.format(Locale.US, " (PASS=%d WARN=%d FAIL=%d)",
                        countByVerdict(Verdict.PASS), countByVerdict(Verdict.WARN), countByVerdict(Verdict.FAIL)))
                .append('\n');
        if (!abortReason.isEmpty()) {
            sb.append("Iptal  : ").append(abortReason).append('\n');
        }
        if (!Double.isNaN(returnErrXYIn)) {
            sb.append(String.format(Locale.US, "Donus  : %.2f in / %.1f deg\n", returnErrXYIn, returnErrHDeg));
        }
        sb.append("\nADIMLAR:\n");
        for (StepReport r : reports) {
            sb.append("  ").append(r.oneLine()).append('\n');
        }
        sb.append("\nTESHIS:\n");
        for (String line : diagnosisLines()) {
            sb.append("  ").append(line).append('\n');
        }
        return sb.toString();
    }

    // ---- getters for OpMode telemetry & tests

    public TestId test() { return test; }
    public RunMode mode() { return mode; }
    public ParkSlot parkSlot() { return parkSlot; }
    public State state() { return state; }
    public ActionSequence sequence() { return sequence; }
    public List<StepReport> reports() { return Collections.unmodifiableList(reports); }
    public List<Sample> samples() { return Collections.unmodifiableList(samples); }
    public StepReport lastReport() { return reports.isEmpty() ? null : reports.get(reports.size() - 1); }
    public double returnErrXYIn() { return returnErrXYIn; }
    public double returnErrHDeg() { return returnErrHDeg; }
    public String abortReason() { return abortReason; }

    public double[] currentTargetXYH() { return stepTargetXYH; }

    public String nextStepLabel() {
        if (sequence == null || !sequence.isRunning()) return "-";
        return sequence.status();
    }

    // ---- math helpers

    /** Distance from robot's bounding box to its own alliance wall (must be >= 2.0" for +3 LEAVE). */
    public static double allianceWallGapIn(Alliance alliance, Pose p) {
        double co = Math.cos(p.heading()), si = Math.sin(p.heading());
        double f = FieldGeom.centerFromFront(), b = FieldGeom.centerFromBack();
        double l = FieldGeom.centerFromLeft(), r = FieldGeom.centerFromRight();
        double[][] local = {{f, l}, {-b, l}, {-b, -r}, {f, -r}};
        double minX = Double.POSITIVE_INFINITY, maxX = Double.NEGATIVE_INFINITY;
        for (double[] c : local) {
            double wx = p.x() + c[0] * co - c[1] * si;
            if (wx < minX) minX = wx;
            if (wx > maxX) maxX = wx;
        }
        return alliance == Alliance.RED ? (minX - FieldGeom.wallMin()) : (FieldGeom.wallMax() - maxX);
    }

    /** Perpendicular distance from point (px, py) to the infinite line through (ax, ay)-(bx, by). */
    public static double crossTrackError(double ax, double ay, double bx, double by, double px, double py) {
        double dx = bx - ax, dy = by - ay;
        double len = Math.hypot(dx, dy);
        if (len < 1e-6) return Math.hypot(px - ax, py - ay);
        return Math.abs((px - ax) * dy - (py - ay) * dx) / len;
    }

    private static double wrap180Deg(double a) {
        return ((a + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }

    private static String fmtOpt(double v, String fmt) {
        return Double.isNaN(v) ? "" : String.format(Locale.US, fmt, v);
    }
}
