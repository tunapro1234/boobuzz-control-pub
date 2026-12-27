import org.firstinspires.ftc.teamcode.FsaShooterCore;

import java.io.File;
import java.io.FileOutputStream;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * Pure-JVM Cross-Robot, JSON Persistence &amp; Edge-Case Verification Desk for {@link FsaShooterCore}.
 *
 * Zero FTC / Android / Gradle dependencies: drives the actual production {@link FsaShooterCore}
 * against a 1 ms sub-stepped continuous flywheel physics plant across 6 robot archetypes:
 *   - R1_HeavySteel, R2_Zaganos, R3_LightStealth, R4_SlowLoop20Hz, R5_FastLoop100Hz
 *   - R6_HighRpm_EdgeCases: 8192 CPR @ 4500 RPM 16-bit wrap (spinup + cold-start),
 *     11.0 V sag (0 false faults), OFF->ON clean reset, 45% torque-loss fault confirm (~1.0-1.4 s)
 *     &amp; auto-clear (~2.0 s), RecoveryFSA manual/auto fault repair verification
 *   - JSON persistence: toJson &lt;-&gt; fromJson round-trip, unknown/corrupt safety, atomic save/load,
 *     and Stage-2 BallTunar partial update preserving all Stage-1 gains
 *   - ZAGANOS A/B comparison (Baseline FSA vs HMM DelayAligned) + strict 0 NaN/Infinity check
 */
public final class FsaShooterDeskTest {
    private static final double NOM_V = 12.0;
    private static final double DT_SUB = 0.001;
    private static final double BURST_SPACING_S = 0.220;
    private static final int N_BURSTS = 20;
    private static final double CALM_SEC = 30.0;

    private static int nanInfCount = 0;

    private static void checkFinite(double... vals) {
        for (double v : vals) {
            if (!Double.isFinite(v)) nanInfCount++;
        }
    }

    private static double clip(double v, double lo, double hi) {
        if (v < lo) return lo;
        if (v > hi) return hi;
        return v;
    }

    // ==================== Robot Archetype & Metrics ====================
    private static final class RobotSpec {
        final String name;
        final double b0, tau, kS, kV;
        final double targetRpm, targetDropRpm, ballDurSec;
        final double dtMean, dtStd, dtMin, dtMax;
        final double lPlant, noiseMult, ticksPerRev;
        double ballAreaNom;

        RobotSpec(String name, double b0, double tau, double kS, double kV,
                  double targetRpm, double targetDropRpm, double ballDurSec,
                  double dtMean, double dtStd, double dtMin, double dtMax,
                  double lPlant, double noiseMult, double ticksPerRev) {
            this.name = name;
            this.b0 = b0;
            this.tau = tau;
            this.kS = kS;
            this.kV = kV;
            this.targetRpm = targetRpm;
            this.targetDropRpm = targetDropRpm;
            this.ballDurSec = ballDurSec;
            this.dtMean = dtMean;
            this.dtStd = dtStd;
            this.dtMin = dtMin;
            this.dtMax = dtMax;
            this.lPlant = lPlant;
            this.noiseMult = noiseMult;
            this.ticksPerRev = ticksPerRev;
        }
    }

    private static final class Pulse {
        final double tOn, dur, area, skew;
        Pulse(double tOn, double dur, double area, double skew) {
            this.tOn = tOn;
            this.dur = dur;
            this.area = area;
            this.skew = skew;
        }
    }

    private static final class EpisodeResult {
        final double[] wTrueSub;
        final double[] powLoop;
        final double[] pBallLoop;
        final boolean[] faultConfirmedLoop;
        final boolean[] faultRepairLoop;

        EpisodeResult(double[] wTrueSub, double[] powLoop, double[] pBallLoop,
                      boolean[] faultConfirmedLoop, boolean[] faultRepairLoop) {
            this.wTrueSub = wTrueSub;
            this.powLoop = powLoop;
            this.pBallLoop = pBallLoop;
            this.faultConfirmedLoop = faultConfirmedLoop;
            this.faultRepairLoop = faultRepairLoop;
        }
    }

    private static final class Metrics {
        double recAllMedMs;
        double recB4MedMs;
        double overshootMeanRpm;
        double calmPowStd;
        double hmmDetPct;
        double calmFpPct;
        int falseFaultFrames;
    }

    private static final class AssertionRecord {
        final String scenario;
        final String check;
        final boolean passed;
        final String detail;
        AssertionRecord(String scenario, String check, boolean passed, String detail) {
            this.scenario = scenario;
            this.check = check;
            this.passed = passed;
            this.detail = detail;
        }
    }

    private static final List<AssertionRecord> ASSERTIONS = new ArrayList<>();

    private static void check(String scenario, String name, boolean cond, String detail) {
        ASSERTIONS.add(new AssertionRecord(scenario, name, cond, detail));
    }

    // ==================== Signal & Noise Generators ====================
    private static double[] sampleLoopSchedule(Random rng, double duration, RobotSpec r) {
        List<Double> ts = new ArrayList<>();
        double t = 0.0;
        ts.add(0.0);
        while (t < duration) {
            double dt = clip(r.dtMean + rng.nextGaussian() * r.dtStd, r.dtMin, r.dtMax);
            t += dt;
            ts.add(t);
        }
        double[] out = new double[ts.size()];
        for (int i = 0; i < out.length; i++) out[i] = ts.get(i);
        return out;
    }

    private static double[] generateEncoderNoise(Random rng, double[] ts, RobotSpec r) {
        double phi0 = rng.nextDouble() * 2.0 * Math.PI;
        double fRev = Math.max(12.0, r.targetRpm / 60.0 * 0.7);
        double[] n = new double[ts.length];
        for (int i = 0; i < ts.length; i++) {
            double ripple = 8.4 * Math.sin(2.0 * Math.PI * fRev * ts[i] + phi0);
            double white = rng.nextGaussian() * 13.23;
            n[i] = r.noiseMult * (ripple + white);
        }
        return n;
    }

    private static double[] generateBatteryTrue(Random rng, int nSub, double duration,
                                                boolean isBurst, List<Pulse> pulses) {
        double[] v = new double[nSub];
        if (isBurst) {
            double t0 = (pulses != null && !pulses.isEmpty()) ? pulses.get(0).tOn - 0.10 : 0.50;
            double t1 = (pulses != null && !pulses.isEmpty()) ? pulses.get(pulses.size() - 1).tOn + 0.20 : 1.50;
            double span = Math.max(0.2, t1 - t0);
            for (int i = 0; i < nSub; i++) {
                double t = i * DT_SUB;
                double frac = clip((t - t0) / span, 0.0, 1.0);
                double vt = 11.5 - 1.0 * frac;
                if (pulses != null) {
                    for (Pulse p : pulses) {
                        if (t >= p.tOn && t <= p.tOn + 0.12) {
                            vt -= 0.22 * Math.sin(Math.PI * (t - p.tOn) / 0.12);
                        }
                    }
                }
                v[i] = vt;
            }
        } else {
            Arrays.fill(v, 11.8);
            for (int i = 0; i < nSub; i++) {
                double t = i * DT_SUB;
                v[i] -= 0.35 * (t / Math.max(1.0, duration));
            }
            double tCur = 2.0;
            while (tCur < duration - 1.5) {
                double dur = 0.35 + rng.nextDouble() * 0.55;
                double depth = 0.6 + rng.nextDouble() * 0.7;
                int i0 = Math.max(0, (int) Math.floor(tCur / DT_SUB));
                int i1 = Math.min(nSub - 1, (int) Math.ceil((tCur + dur) / DT_SUB));
                for (int i = i0; i <= i1; i++) {
                    double ph = clip((i * DT_SUB - tCur) / dur, 0.0, 1.0);
                    v[i] -= depth * Math.pow(Math.sin(Math.PI * ph), 0.7);
                }
                tCur += 3.2 + rng.nextDouble() * 3.8;
            }
            for (int i = 0; i < nSub; i++) v[i] = clip(v[i], 8.8, 12.8);
        }
        return v;
    }

    private static double[] buildDisturbanceArray(int nSub, List<Pulse> pulses) {
        double[] d = new double[nSub];
        if (pulses == null) return d;
        for (Pulse p : pulses) {
            int i0 = Math.max(0, (int) Math.floor(p.tOn / DT_SUB));
            int i1 = Math.min(nSub, (int) Math.ceil((p.tOn + p.dur) / DT_SUB) + 1);
            if (i1 <= i0) continue;
            double[] shape = new double[i1 - i0];
            double sum = 0.0;
            double pExp = 1.2 * p.skew;
            double qExp = 1.6 / p.skew;
            for (int i = i0; i < i1; i++) {
                double u = (i * DT_SUB - p.tOn) / p.dur;
                if (u > 0.0 && u < 1.0) {
                    double val = Math.pow(u, pExp) * Math.pow(1.0 - u, qExp);
                    shape[i - i0] = val;
                    sum += val;
                }
            }
            double norm = sum * DT_SUB;
            if (norm > 1e-12) {
                for (int i = i0; i < i1; i++) d[i] += p.area * (shape[i - i0] / norm);
            }
        }
        return d;
    }

    private static List<Pulse> samplePulses(Random rng, RobotSpec r, double tFirst, int nBalls) {
        List<Pulse> list = new ArrayList<>();
        double tCur = tFirst;
        for (int i = 0; i < nBalls; i++) {
            double dur = clip(r.ballDurSec * (0.88 + 0.24 * rng.nextDouble()), 0.045, 0.130);
            double area = r.ballAreaNom * (0.86 + 0.30 * rng.nextDouble());
            double skew = 0.78 + 0.37 * rng.nextDouble();
            list.add(new Pulse(tCur, dur, area, skew));
            tCur += BURST_SPACING_S + (-0.008 + 0.016 * rng.nextDouble());
        }
        return list;
    }

    // ==================== ShooterTunar Gain Synthesis ====================
    private static double[] estimateNoiseStd(RobotSpec r, double tauF) {
        Random rng = new Random(12345L);
        double[] ts = sampleLoopSchedule(rng, 10.0, r);
        double[] nRaw = generateEncoderNoise(rng, ts, r);
        double[] nFilt = new double[ts.length];
        double f = 0.0;
        for (int i = 0; i < ts.length; i++) {
            double dt = i > 0 ? (ts[i] - ts[i - 1]) : r.dtMean;
            if (tauF > 0.0 && dt > 0.0 && dt < 0.10) {
                f += (dt / (tauF + dt)) * (nRaw[i] - f);
            } else {
                f = nRaw[i];
            }
            nFilt[i] = f;
        }
        List<Double> rawTail = new ArrayList<>(), filtTail = new ArrayList<>();
        for (int i = 0; i < ts.length; i++) {
            if (ts[i] >= 1.0) {
                rawTail.add(nRaw[i]);
                filtTail.add(nFilt[i]);
            }
        }
        return new double[]{std(rawTail), std(filtTail)};
    }

    private static FsaShooterCore.Config synthesizeTunarConfigFromNoise(
            RobotSpec r, double noiseRaw, double noiseFilt, boolean ballDetEnabled, boolean legacyCrushed) {
        double dead = clip(r.lPlant + 0.5 * r.dtMean, 0.025, 0.140);
        double dtLoop = clip(r.dtMean, 0.004, 0.100);
        double lamFsa = Math.max(0.095, Math.max(2.2 * dtLoop, 1.35 * dead));
        double kpDyn = 1.0 / (r.b0 * lamFsa);
        double headroom = Math.max(0.20, 1.0 - (r.kS + r.kV * r.targetRpm));
        double kqDyn = Math.min(headroom / (25.0 * 25.0), 0.11 / Math.max(50.0, r.b0 * (dead + 0.5 * dtLoop)));

        double kpFsa;
        double kqNoiseCap;
        double qDeadzoneRpm;
        double tauF;
        if (legacyCrushed || noiseFilt <= 8.0) {
            double noiseEff = Math.max(2.0, noiseFilt / 1.5);
            kpFsa = Math.min(kpDyn, 0.018 / noiseEff);
            kqNoiseCap = 0.018 / Math.max(36.0, Math.pow(2.0 * noiseFilt, 2));
            qDeadzoneRpm = 0.0;
            tauF = 0.028;
        } else {
            kpFsa = Math.min(kpDyn, 0.058 / Math.max(2.0, noiseFilt));
            double baseNoise = 4.0;
            kqNoiseCap = 0.018 / Math.max(36.0, Math.pow(2.0 * baseNoise, 2));
            qDeadzoneRpm = 0.90 * noiseFilt;
            tauF = Math.min(0.036, 0.028 + 0.0004 * (noiseFilt - 8.0));
        }
        double kqWs = Math.min(0.30 * kqDyn, kqNoiseCap);
        double kiFsa = clip(0.0005 * (4463.0 / Math.max(200.0, r.b0)), 0.00025, 0.0012);

        FsaShooterCore.Config c = new FsaShooterCore.Config();
        c.kS = r.kS;
        c.kV = r.kV;
        c.kP = kpFsa;
        c.kI = kiFsa;
        c.kQ = kqWs;
        c.qDeadzoneRpm = qDeadzoneRpm;
        c.deadTimeSec = dead;
        c.plantAccel = r.b0;
        c.coastTauSec = r.tau;
        c.rpmFilterTauSec = tauF;
        c.noiseStdRpm = noiseRaw;
        c.iZoneRpm = 30.0;
        double rawReadyTol = Math.max(20.0, Math.max(0.02 * r.targetRpm, 2.5 * noiseFilt));
        c.readyToleranceRpm = legacyCrushed ? rawReadyTol : Math.min(rawReadyTol, Math.max(55.0, 0.04 * r.targetRpm));
        c.maxRpm = Math.max(2500.0, r.targetRpm * 2.0);
        c.ticksPerRev = r.ticksPerRev;
        c.wheelPerEncoder = 1.0;
        c.expectedBallDropRpm = 0.0; // out-of-the-box physics auto-drop 0.024 * plantAccel
        c.ballDurationSec = 0.080;
        c.ballDetectionEnabled = ballDetEnabled;
        c.faultAutoRepairEnabled = true;
        c.faultConfirmSec = 1.0;
        return c;
    }

    private static FsaShooterCore.Config synthesizeTunarConfig(RobotSpec r, boolean ballDetEnabled) {
        double[] ns = estimateNoiseStd(r, 0.028);
        return synthesizeTunarConfigFromNoise(r, ns[0], ns[1], ballDetEnabled, false);
    }

    // ==================== 1 ms Continuous Plant Running ACTUAL FsaShooterCore ====================
    private static EpisodeResult runEpisode(
            RobotSpec r, FsaShooterCore.Config cfg, double[] tsLoop, double[] noiseLoop,
            double[] vTrueSub, double[] dBallSub, boolean[] feedingLoop, long voltNoiseSeed) {
        int nSub = vTrueSub.length;
        int delaySteps = (int) Math.round(r.lPlant / DT_SUB);
        double v0 = vTrueSub[0];
        double uEq0 = r.kS + r.kV * r.targetRpm;
        double pInit = clip(uEq0 * NOM_V / v0, 0.0, 1.0);

        double[] pBuf = new double[nSub + delaySteps + 10];
        Arrays.fill(pBuf, pInit);

        FsaShooterCore core = new FsaShooterCore(cfg.copy());
        core.setTargetRpm(r.targetRpm);

        // Pre-fill history naturally by stepping 0.30 s at nominal target speed before t=0
        double posTicks = 0.0;
        double w = r.targetRpm;
        double pCmd = pInit;
        int preSteps = Math.max(10, (int) Math.ceil(0.30 / r.dtMean));
        for (int k = 0; k < preSteps; k++) {
            posTicks += (w / 60.0) * r.ticksPerRev * r.dtMean;
            pCmd = core.update((int) Math.round(posTicks), (w / 60.0) * r.ticksPerRev, v0, false, r.dtMean);
            checkFinite(pCmd, core.rpm(), core.predictedRpm(), core.ballProbability(), core.faultProbability());
        }

        Random vRng = new Random(voltNoiseSeed);
        double polledV = v0;
        double lastVoltPollSec = -1.0;

        int mLoops = tsLoop.length;
        double[] wAtSub = new double[nSub];
        double[] powLoop = new double[mLoops];
        double[] pBallLoop = new double[mLoops];
        boolean[] faultLoop = new boolean[mLoops];
        boolean[] repairLoop = new boolean[mLoops];

        int curSub = 0;
        for (int i = 0; i < mLoops; i++) {
            double tI = tsLoop[i];
            int targetSub = Math.min(nSub - 1, (int) Math.round(tI / DT_SUB));
            while (curSub < targetSub) {
                pBuf[curSub + delaySteps] = pCmd;
                double pDel = pBuf[curSub];
                double vMotor = vTrueSub[curSub];
                double dw;
                if (pDel <= 1e-4) {
                    dw = -w / r.tau - dBallSub[curSub];
                } else {
                    double u12 = pDel * vMotor / NOM_V;
                    dw = r.b0 * (u12 - (r.kS + r.kV * w)) - dBallSub[curSub];
                }
                w = Math.max(0.0, w + dw * DT_SUB);
                posTicks += (w / 60.0) * r.ticksPerRev * DT_SUB;
                wAtSub[curSub] = w;
                curSub++;
            }
            wAtSub[curSub] = w;

            double dt = i > 0 ? (tsLoop[i] - tsLoop[i - 1]) : r.dtMean;
            double rawRpmMeas = Math.max(0.0, w + noiseLoop[i]);
            if (lastVoltPollSec < 0.0 || tI - lastVoltPollSec >= 0.050) {
                polledV = vTrueSub[curSub] + (voltNoiseSeed == 0L ? 0.0 : vRng.nextGaussian() * 0.06);
                lastVoltPollSec = tI;
            }

            pCmd = core.update((int) Math.round(posTicks), (rawRpmMeas / 60.0) * r.ticksPerRev,
                    polledV, feedingLoop[i], dt);
            checkFinite(pCmd, core.rpm(), core.rawRpm(), core.predictedRpm(),
                    core.ballProbability(), core.faultProbability(), core.estimatedBiasU(), core.estimatedAccel());

            powLoop[i] = core.power();
            pBallLoop[i] = core.ballProbability();
            faultLoop[i] = core.isFaultConfirmed();
            repairLoop[i] = core.isFaultRepairActive();
        }
        return new EpisodeResult(wAtSub, powLoop, pBallLoop, faultLoop, repairLoop);
    }

    private static double calibrateBallArea(RobotSpec r, FsaShooterCore.Config baseCfg) {
        double dur = 1.4;
        int nSub = (int) Math.round(dur / DT_SUB) + 1;
        int nLoop = (int) Math.floor(dur / r.dtMean) + 1;
        double[] tsLoop = new double[nLoop];
        for (int i = 0; i < nLoop; i++) tsLoop[i] = i * r.dtMean;
        double[] nZero = new double[nLoop];
        double[] vTrue = new double[nSub];
        Arrays.fill(vTrue, 11.2);
        boolean[] feed = new boolean[nLoop];
        Arrays.fill(feed, true);

        double lo = r.targetDropRpm * 0.8, hi = r.targetDropRpm * 2.5;
        for (int iter = 0; iter < 18; iter++) {
            double mid = 0.5 * (lo + hi);
            List<Pulse> pulses = new ArrayList<>();
            pulses.add(new Pulse(0.45, r.ballDurSec, mid, 0.95));
            double[] db = buildDisturbanceArray(nSub, pulses);
            EpisodeResult ep = runEpisode(r, baseCfg, tsLoop, nZero, vTrue, db, feed, 0L);
            int i0 = (int) Math.round(0.45 / DT_SUB);
            int i1 = Math.min(nSub, (int) Math.round((0.45 + r.ballDurSec + 0.08) / DT_SUB));
            double minW = Double.MAX_VALUE;
            for (int k = i0; k < i1; k++) if (ep.wTrueSub[k] < minW) minW = ep.wTrueSub[k];
            double obsDrop = r.targetRpm - minW;
            if (obsDrop < r.targetDropRpm) lo = mid;
            else hi = mid;
        }
        return 0.5 * (lo + hi);
    }

    // ==================== Evaluate One Robot Under Actual FsaShooterCore ====================
    private static Metrics evaluateRobot(RobotSpec r, FsaShooterCore.Config cfg, long seedBase) {
        Random rng = new Random(seedBase);
        double burstDur = 2.6;
        int nSubBurst = (int) Math.round(burstDur / DT_SUB) + 1;
        double tolRpm = 20.0;

        List<Double> allRec = new ArrayList<>();
        List<Double> b4Rec = new ArrayList<>();
        List<Double> maxOvs = new ArrayList<>();
        int hmmDet = 0, hmmTot = 0, falseFaults = 0;

        for (int b = 0; b < N_BURSTS; b++) {
            double[] tsL = sampleLoopSchedule(rng, burstDur, r);
            double[] nL = generateEncoderNoise(rng, tsL, r);
            double tFirst = 0.55 + (-0.03 + 0.06 * rng.nextDouble());
            List<Pulse> pulses = samplePulses(rng, r, tFirst, 4);
            double[] vSub = generateBatteryTrue(rng, nSubBurst, burstDur, true, pulses);
            double[] dbSub = buildDisturbanceArray(nSubBurst, pulses);
            boolean[] fdL = new boolean[tsL.length];
            double tLast = pulses.get(pulses.size() - 1).tOn;
            for (int i = 0; i < tsL.length; i++) {
                fdL[i] = (tsL[i] >= tFirst - 0.15) && (tsL[i] <= tLast + 0.30);
            }

            EpisodeResult ep = runEpisode(r, cfg, tsL, nL, vSub, dbSub, fdL, seedBase + 100L + b);
            for (boolean f : ep.faultConfirmedLoop) if (f) falseFaults++;

            for (int bi = 0; bi < pulses.size(); bi++) {
                Pulse p = pulses.get(bi);
                boolean isLast = (bi == pulses.size() - 1);
                double tEnd = isLast ? Math.min(tsL[tsL.length - 1], p.tOn + 0.900) : pulses.get(bi + 1).tOn;
                double winMs = (tEnd - p.tOn) * 1000.0;

                int iDip0 = Math.min(nSubBurst - 1, (int) Math.round((p.tOn + 0.025) / DT_SUB));
                int iDip1 = Math.min(nSubBurst, (int) Math.round(Math.min(tEnd, p.tOn + Math.max(0.145, p.dur + r.lPlant + 0.04)) / DT_SUB));
                int iEnd = Math.min(nSubBurst, (int) Math.round(tEnd / DT_SUB));
                double recT = winMs;
                if (iDip1 > iDip0) {
                    int iMin = iDip0;
                    for (int k = iDip0 + 1; k < iDip1; k++) {
                        if (ep.wTrueSub[k] < ep.wTrueSub[iMin]) iMin = k;
                    }
                    for (int ik = iMin; ik < iEnd; ik++) {
                        if (Math.abs(ep.wTrueSub[ik] - r.targetRpm) <= tolRpm) {
                            int iTailEnd = isLast ? Math.min(iEnd, ik + 55) : iEnd;
                            boolean ok = true;
                            for (int kt = ik; kt < iTailEnd; kt++) {
                                if (Math.abs(ep.wTrueSub[kt] - r.targetRpm) > tolRpm + 5.0) { ok = false; break; }
                            }
                            if (ok) {
                                recT = ik - p.tOn * 1000.0;
                                break;
                            }
                        }
                    }
                }
                allRec.add(recT);
                if (isLast) b4Rec.add(recT);

                double pk = 0.0;
                boolean anyInWin = false;
                double wEnd = Math.min(tEnd, p.tOn + p.dur + 0.12);
                for (int i = 0; i < tsL.length; i++) {
                    if (tsL[i] >= p.tOn && tsL[i] <= wEnd) {
                        anyInWin = true;
                        if (ep.pBallLoop[i] > pk) pk = ep.pBallLoop[i];
                    }
                }
                if (anyInWin) {
                    hmmTot++;
                    if (pk >= 0.50) hmmDet++;
                }
            }

            int i0 = (int) Math.round(pulses.get(0).tOn / DT_SUB);
            int i1Ov = Math.min(nSubBurst, (int) Math.round((tLast + 0.50) / DT_SUB));
            double maxW = r.targetRpm;
            for (int k = i0; k < i1Ov; k++) if (ep.wTrueSub[k] > maxW) maxW = ep.wTrueSub[k];
            maxOvs.add(Math.max(0.0, maxW - r.targetRpm));
        }

        // Calm run
        int nSubCalm = (int) Math.round(CALM_SEC / DT_SUB) + 1;
        double[] tsC = sampleLoopSchedule(rng, CALM_SEC, r);
        double[] nC = generateEncoderNoise(rng, tsC, r);
        double[] vC = generateBatteryTrue(rng, nSubCalm, CALM_SEC, false, null);
        double[] dbC = new double[nSubCalm];
        boolean[] fdC = new boolean[tsC.length];
        Arrays.fill(fdC, true);
        EpisodeResult calmEp = runEpisode(r, cfg, tsC, nC, vC, dbC, fdC, seedBase + 999L);

        List<Double> calmPows = new ArrayList<>();
        int calmCnt = 0, calmFp = 0;
        for (int i = 0; i < tsC.length; i++) {
            if (tsC[i] >= 2.0) {
                calmPows.add(calmEp.powLoop[i]);
                calmCnt++;
                if (calmEp.pBallLoop[i] > 0.25) calmFp++;
                if (calmEp.faultConfirmedLoop[i]) falseFaults++;
            }
        }

        Metrics m = new Metrics();
        m.recAllMedMs = median(allRec);
        m.recB4MedMs = median(b4Rec);
        m.overshootMeanRpm = mean(maxOvs);
        m.calmPowStd = std(calmPows);
        m.hmmDetPct = 100.0 * hmmDet / Math.max(1, hmmTot);
        m.calmFpPct = 100.0 * calmFp / Math.max(1, calmCnt);
        m.falseFaultFrames = falseFaults;
        return m;
    }

    private static double wrap16(double velTicksPerSec) {
        return (double) ((short) Math.round(velTicksPerSec));
    }

    // ==================== R6: High-RPM Wrap & Edge Cases ====================
    private static String runR6EdgeCases() {
        StringBuilder notes = new StringBuilder();

        // --- 6a. 4500 RPM + 8192 CPR REV Through Bore 16-bit signed short wrap (spinup + cold-start) ---
        {
            double cpr = 8192.0;
            double target = 4500.0;
            double dt = 0.024;
            FsaShooterCore.Config c = new FsaShooterCore.Config();
            c.maxRpm = 6000.0;
            c.rpmFilterTauSec = 0.028;
            c.ticksPerRev = cpr;
            FsaShooterCore core = new FsaShooterCore(c.copy());
            core.setTargetRpm(target);

            double posTicks = 0.0;
            double maxErrSpinHold = 0.0;
            Random rng = new Random(6001L);
            for (int step = 0; step < 160; step++) {
                double t = step * dt;
                double wTrue = t < 1.5 ? (target * (t / 1.5)) : target;
                double measW = wTrue + (t >= 1.5 ? rng.nextGaussian() * 3.0 : 0.0);
                posTicks += (wTrue / 60.0) * cpr * dt;
                double p = core.update((int) Math.round(posTicks), wrap16((measW / 60.0) * cpr), 12.0, false, dt);
                checkFinite(p, core.rawRpm(), core.rpm());
                if (t >= 1.70) {
                    double err = Math.abs(core.rawRpm() - wTrue);
                    if (err > maxErrSpinHold) maxErrSpinHold = err;
                }
            }

            // Cold-start while wheel is ALREADY at 4500 RPM (614,400 ticks/s -> wrapped short = +24,576)
            FsaShooterCore coreCold = new FsaShooterCore(c.copy());
            coreCold.setTargetRpm(target);
            double posCold = 0.0;
            double maxErrColdHold = 0.0;
            for (int step = 0; step < 60; step++) {
                double t = step * dt;
                double measW = target + rng.nextGaussian() * 3.0;
                posCold += (target / 60.0) * cpr * dt;
                double p = coreCold.update((int) Math.round(posCold), wrap16((measW / 60.0) * cpr), 12.0, false, dt);
                checkFinite(p, coreCold.rawRpm(), coreCold.rpm());
                if (t >= 0.20) {
                    double err = Math.abs(coreCold.rawRpm() - target);
                    if (err > maxErrColdHold) maxErrColdHold = err;
                }
            }
            double worstWrapErr = Math.max(maxErrSpinHold, maxErrColdHold);
            check("R6_HighRpm_EdgeCases", "8192CPR_4500RPM_16bit_wrap (spinup+coldstart)",
                    worstWrapErr <= 15.0,
                    String.format(Locale.US, "spinHoldMaxErr=%.2f RPM, coldStartMaxErr=%.2f RPM (limit <=15.0)",
                            maxErrSpinHold, maxErrColdHold));
            notes.append(String.format(Locale.US, "wrapErr=%.1fRPM", worstWrapErr));
        }

        // --- 6b. 11.0 V low battery steady tracking -> 0 false faults ---
        {
            RobotSpec z = makeZaganosSpec();
            FsaShooterCore.Config c = synthesizeTunarConfig(z, true);
            int nSub = (int) Math.round(10.0 / DT_SUB) + 1;
            Random rng = new Random(6002L);
            double[] tsL = sampleLoopSchedule(rng, 10.0, z);
            double[] nL = generateEncoderNoise(rng, tsL, z);
            double[] vSub = new double[nSub];
            Arrays.fill(vSub, 11.0);
            double[] db = new double[nSub];
            boolean[] fd = new boolean[tsL.length];
            Arrays.fill(fd, false);
            EpisodeResult ep = runEpisode(z, c, tsL, nL, vSub, db, fd, 60020L);
            int ff = 0;
            for (boolean f : ep.faultConfirmedLoop) if (f) ff++;
            check("R6_HighRpm_EdgeCases", "11.0V_low_battery_zero_false_faults",
                    ff == 0, "falseFaultFrames=" + ff + " over 10.0s @ 11.0V");
            notes.append(", lowBattFF=").append(ff);
        }

        // --- 6c. OFF -> ON toggle at identical targetRpm after coasting down -> 0 false shots & 0 false faults ---
        {
            RobotSpec z = makeZaganosSpec();
            FsaShooterCore.Config c = synthesizeTunarConfig(z, true);
            FsaShooterCore core = new FsaShooterCore(c);

            int delaySteps = (int) Math.round(z.lPlant / DT_SUB);
            double[] pRing = new double[delaySteps + 1];
            int pIdx = 0;
            double w = 0.0, posTicks = 0.0, pCmd = 0.0;
            Random rng = new Random(6003L);

            core.setTargetRpm(z.targetRpm);
            for (int k = 0; k < 85; k++) {
                for (int s = 0; s < 24; s++) {
                    double pDel = pRing[pIdx];
                    pRing[pIdx] = pCmd;
                    pIdx = (pIdx + 1) % pRing.length;
                    double dw = pDel <= 1e-4 ? (-w / z.tau) : z.b0 * (pDel * 11.6 / NOM_V - (z.kS + z.kV * w));
                    w = Math.max(0.0, w + dw * DT_SUB);
                    posTicks += (w / 60.0) * z.ticksPerRev * DT_SUB;
                }
                double raw = Math.max(0.0, w + rng.nextGaussian() * 13.23);
                pCmd = core.update((int) Math.round(posTicks), (raw / 60.0) * z.ticksPerRev, 11.6, true, 0.024);
                checkFinite(pCmd, core.rpm(), core.predictedRpm());
            }

            core.setTargetRpm(0.0);
            for (int k = 0; k < 63; k++) {
                for (int s = 0; s < 24; s++) {
                    double pDel = pRing[pIdx];
                    pRing[pIdx] = pCmd;
                    pIdx = (pIdx + 1) % pRing.length;
                    double dw = pDel <= 1e-4 ? (-w / z.tau) : z.b0 * (pDel * 11.6 / NOM_V - (z.kS + z.kV * w));
                    w = Math.max(0.0, w + dw * DT_SUB);
                    posTicks += (w / 60.0) * z.ticksPerRev * DT_SUB;
                }
                double raw = Math.max(0.0, w + rng.nextGaussian() * 13.23);
                pCmd = core.update((int) Math.round(posTicks), (raw / 60.0) * z.ticksPerRev, 11.6, true, 0.024);
                checkFinite(pCmd, core.rpm(), core.predictedRpm());
            }
            double coastedRpm = w;

            core.resetShotCount();
            core.setTargetRpm(z.targetRpm);
            int falseFaultSpinup = 0;
            for (int k = 0; k < 105; k++) {
                for (int s = 0; s < 24; s++) {
                    double pDel = pRing[pIdx];
                    pRing[pIdx] = pCmd;
                    pIdx = (pIdx + 1) % pRing.length;
                    double dw = pDel <= 1e-4 ? (-w / z.tau) : z.b0 * (pDel * 11.6 / NOM_V - (z.kS + z.kV * w));
                    w = Math.max(0.0, w + dw * DT_SUB);
                    posTicks += (w / 60.0) * z.ticksPerRev * DT_SUB;
                }
                double raw = Math.max(0.0, w + rng.nextGaussian() * 13.23);
                pCmd = core.update((int) Math.round(posTicks), (raw / 60.0) * z.ticksPerRev, 11.6, true, 0.024);
                checkFinite(pCmd, core.rpm(), core.predictedRpm());
                if (core.isFaultConfirmed()) falseFaultSpinup++;
            }
            int shotsOnSpinup = core.shotCount();
            check("R6_HighRpm_EdgeCases", "OFF_to_ON_identical_target_zero_false_shots_and_faults",
                    shotsOnSpinup == 0 && falseFaultSpinup == 0 && coastedRpm < 450.0,
                    String.format(Locale.US, "coastedRpm=%.0f, spinupShots=%d, spinupFalseFaults=%d",
                            coastedRpm, shotsOnSpinup, falseFaultSpinup));
            notes.append(", offOnShots=").append(shotsOnSpinup);
        }

        // --- 6d. Default RecoveryFSA ON (1.0 s confirm): sustained 28% torque loss auto-confirms & auto-repairs ---
        {
            FsaShooterCore.Config defaultCfg = new FsaShooterCore.Config();
            check("R6_HighRpm_EdgeCases", "RecoveryFSA_defaults_enabled_with_1_0s_confirm",
                    defaultCfg.faultAutoRepairEnabled && Math.abs(defaultCfg.faultConfirmSec - 1.0) < 1e-9,
                    String.format(Locale.US, "faultAutoRepairEnabled=%s, faultConfirmSec=%.2f",
                            defaultCfg.faultAutoRepairEnabled, defaultCfg.faultConfirmSec));

            RobotSpec z = makeZaganosSpec();
            FsaShooterCore.Config c = synthesizeTunarConfig(z, true); // faultAutoRepairEnabled = true, faultConfirmSec = 1.0
            FsaShooterCore core = new FsaShooterCore(c);
            core.setTargetRpm(z.targetRpm);

            int delaySteps = (int) Math.round(z.lPlant / DT_SUB);
            double[] pRing = new double[delaySteps + 1];
            double pInit = clip((z.kS + z.kV * z.targetRpm) * NOM_V / 11.6, 0.0, 1.0);
            Arrays.fill(pRing, pInit);
            int pIdx = 0;
            double w = z.targetRpm, posTicks = 0.0, pCmd = pInit;
            Random rng = new Random(6004L);

            double t = 0.0, dt = 0.024;
            double tFaultStart = 1.20;
            boolean prematureFault = false;
            double tConfirmed = Double.NaN;
            double errBeforeRepair = 0.0, errAfterRepair = 0.0, peakBias = 0.0;
            while (t < 8.50) {
                double torqueScale = (t >= tFaultStart) ? 0.72 : 1.0;
                for (int s = 0; s < 24; s++) {
                    double pDel = pRing[pIdx];
                    pRing[pIdx] = pCmd;
                    pIdx = (pIdx + 1) % pRing.length;
                    double u12 = pDel * 11.6 / NOM_V;
                    double dw = pDel <= 1e-4 ? (-w / z.tau) : z.b0 * (torqueScale * u12 - (z.kS + z.kV * w));
                    w = Math.max(0.0, w + dw * DT_SUB);
                    posTicks += (w / 60.0) * z.ticksPerRev * DT_SUB;
                }
                t += dt;
                double raw = Math.max(0.0, w + rng.nextGaussian() * 6.0);
                pCmd = core.update((int) Math.round(posTicks), (raw / 60.0) * z.ticksPerRev, 11.6, false, dt);
                checkFinite(pCmd, core.rpm(), core.faultProbability(), core.estimatedBiasU(), core.estimatedAccel());

                if (t < tFaultStart + 0.80 && core.isFaultConfirmed()) prematureFault = true;
                if (Double.isNaN(tConfirmed) && core.isFaultConfirmed() && t >= tFaultStart) {
                    tConfirmed = t - tFaultStart;
                    errBeforeRepair = z.targetRpm - w;
                }
                if (core.estimatedBiasU() > peakBias) peakBias = core.estimatedBiasU();
                if (t >= 7.50) errAfterRepair = Math.max(errAfterRepair, Math.abs(z.targetRpm - w));
            }
            boolean autoRepaired = !prematureFault && !Double.isNaN(tConfirmed)
                    && tConfirmed >= 1.0 && tConfirmed <= 2.5
                    && core.isFaultRepairActive() && peakBias > 0.05 && errAfterRepair < 20.0;
            check("R6_HighRpm_EdgeCases", "RecoveryFSA_default_ON_1_0s_confirm_auto_repairs_torque_loss",
                    autoRepaired,
                    String.format(Locale.US, "premature=%s, tConfirm=%.2fs, errBefore=%.1f, errAfter=%.1f, peakBias=%.3f",
                            prematureFault, tConfirmed, errBeforeRepair, errAfterRepair, peakBias));
            notes.append(String.format(Locale.US, ", autoRecoveryFSA=%.2fs/bias=%.2f", tConfirmed, peakBias));
        }

        // --- 6e. Fault auto-clear (~2.0 s healthy) + manual enableFaultRepairNow() when auto-repair is disabled ---
        {
            RobotSpec z = makeZaganosSpec();
            FsaShooterCore.Config c = synthesizeTunarConfig(z, true);
            c.faultAutoRepairEnabled = false;
            FsaShooterCore core = new FsaShooterCore(c);
            core.setTargetRpm(z.targetRpm);

            int delaySteps = (int) Math.round(z.lPlant / DT_SUB);
            double[] pRing = new double[delaySteps + 1];
            double pInit = clip((z.kS + z.kV * z.targetRpm) * NOM_V / 11.6, 0.0, 1.0);
            Arrays.fill(pRing, pInit);
            int pIdx = 0;
            double w = z.targetRpm, posTicks = 0.0, pCmd = pInit;
            Random rng = new Random(6005L);

            double t = 0.0, dt = 0.024;
            double tFaultStart = 1.50;
            double tFaultEnd = 4.20;
            boolean everRepairActive = false;
            double tConfirmed = Double.NaN, tFirstHealthyInBand = Double.NaN, tCleared = Double.NaN;
            boolean prevConfirmed = false;

            while (t < 8.50) {
                double torqueScale = (t >= tFaultStart && t < tFaultEnd) ? 0.55 : 1.0;
                for (int s = 0; s < 24; s++) {
                    double pDel = pRing[pIdx];
                    pRing[pIdx] = pCmd;
                    pIdx = (pIdx + 1) % pRing.length;
                    double u12 = pDel * 11.6 / NOM_V;
                    double dw = pDel <= 1e-4 ? (-w / z.tau) : z.b0 * (torqueScale * u12 - (z.kS + z.kV * w));
                    w = Math.max(0.0, w + dw * DT_SUB);
                    posTicks += (w / 60.0) * z.ticksPerRev * DT_SUB;
                }
                t += dt;
                double raw = Math.max(0.0, w + rng.nextGaussian() * 8.0);
                pCmd = core.update((int) Math.round(posTicks), (raw / 60.0) * z.ticksPerRev, 11.6, false, dt);
                checkFinite(pCmd, core.rpm(), core.faultProbability(), core.estimatedBiasU());
                if (core.isFaultRepairActive()) everRepairActive = true;
                boolean conf = core.isFaultConfirmed();
                if (Double.isNaN(tConfirmed) && conf && t >= tFaultStart) tConfirmed = t - tFaultStart;
                if (t >= tFaultEnd) {
                    if (Double.isNaN(tFirstHealthyInBand) && Math.abs(z.targetRpm - core.rpm()) <= c.readyToleranceRpm) {
                        tFirstHealthyInBand = t;
                    }
                    if (prevConfirmed && !conf && Double.isNaN(tCleared)) {
                        tCleared = (t - (Double.isNaN(tFirstHealthyInBand) ? tFaultEnd : tFirstHealthyInBand)) + dt;
                    }
                }
                prevConfirmed = conf;
            }
            boolean clearOk = !Double.isNaN(tConfirmed) && tConfirmed >= 1.0 && tConfirmed <= 2.5
                    && !Double.isNaN(tCleared) && tCleared >= 2.0 && tCleared <= 3.0
                    && !core.isFaultConfirmed() && !everRepairActive;
            check("R6_HighRpm_EdgeCases", "fault_confirm_and_2s_healthy_autoclear_when_auto_repair_off",
                    clearOk,
                    String.format(Locale.US, "tConfirm=%.2fs, tClear=%.2fs, repairActive=%s",
                            tConfirmed, tCleared, everRepairActive));
        }

        // --- 6f. Adversarial NaN / Infinity resilience across update() and peekFilteredRpm() ---
        {
            RobotSpec z = makeZaganosSpec();
            FsaShooterCore core = new FsaShooterCore(synthesizeTunarConfig(z, true));
            core.setTargetRpm(Double.NaN);
            core.setOpenLoopPower(Double.POSITIVE_INFINITY);
            core.setTargetRpm(z.targetRpm);
            double pk1 = core.peekFilteredRpm(0, Double.NaN, Double.NaN, Double.NaN);
            double u1 = core.update(0, Double.NaN, Double.NaN, true, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
            double u2 = core.update(100, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY, true,
                    Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY);
            double u3 = core.update(200, (z.targetRpm / 60.0) * z.ticksPerRev, 12.0, false, 0.024, 1.0);
            checkFinite(pk1, u1, u2, u3, core.rpm(), core.rawRpm(), core.predictedRpm(),
                    core.integral(), core.ballProbability(), core.faultProbability(),
                    core.estimatedBiasU(), core.estimatedAccel());
            check("R6_HighRpm_EdgeCases", "adversarial_NaN_Inf_inputs_stay_finite_and_recover",
                    Double.isFinite(pk1) && Double.isFinite(u1) && Double.isFinite(u2) && Double.isFinite(u3)
                            && Double.isFinite(core.rpm()) && Double.isFinite(core.integral()) && u3 >= 0.0 && u3 <= 1.0,
                    String.format(Locale.US, "u1=%.3f u2=%.3f u3=%.3f rpm=%.1f", u1, u2, u3, core.rpm()));
        }

        // --- 6g. Test A: Cold-spinup belt-break (0 -> 1400 RPM, 50% torque loss + heavy drag, feeding = false) ---
        {
            RobotSpec z = makeZaganosSpec();
            FsaShooterCore.Config c = synthesizeTunarConfig(z, true);
            FsaShooterCore core = new FsaShooterCore(c);
            double target = 1400.0;
            core.setTargetRpm(target);

            int delaySteps = (int) Math.round(z.lPlant / DT_SUB);
            double[] pRing = new double[delaySteps + 1];
            int pIdx = 0;
            double w = 0.0, posTicks = 0.0, pCmd = 0.0;
            Random rng = new Random(6007L);

            double t = 0.0, dt = 0.024;
            double tConfirmed = Double.NaN;
            double rpmAtConfirm = 0.0;
            double maxErrFinal = 0.0;
            boolean everReadyAfterRepair = false;
            while (t < 6.00) {
                for (int s = 0; s < 24; s++) {
                    double pDel = pRing[pIdx];
                    pRing[pIdx] = pCmd;
                    pIdx = (pIdx + 1) % pRing.length;
                    double u12 = pDel * 11.6 / NOM_V;
                    // 50% motor torque loss + heavy belt/bearing drag (+0.09 u12 eq)
                    double dw = pDel <= 1e-4 ? (-w / z.tau)
                            : (0.50 * z.b0 * (u12 - (z.kS + z.kV * w)) - 0.09 * z.b0);
                    w = Math.max(0.0, w + dw * DT_SUB);
                    posTicks += (w / 60.0) * z.ticksPerRev * DT_SUB;
                }
                t += dt;
                double raw = Math.max(0.0, w + rng.nextGaussian() * 8.0);
                pCmd = core.update((int) Math.round(posTicks), (raw / 60.0) * z.ticksPerRev, 11.6, false, dt);
                checkFinite(pCmd, core.rpm(), core.faultProbability(), core.estimatedBiasU(), core.estimatedAccel());
                if (Double.isNaN(tConfirmed) && core.isFaultConfirmed()) {
                    tConfirmed = t;
                    rpmAtConfirm = w;
                }
                if (core.isFaultRepairActive() && core.isReady()) everReadyAfterRepair = true;
                if (t >= 5.00) maxErrFinal = Math.max(maxErrFinal, Math.abs(target - w));
            }
            boolean testAOk = !Double.isNaN(tConfirmed) && tConfirmed >= 0.95 && tConfirmed <= 1.35
                    && core.isFaultConfirmed() && core.isFaultRepairActive()
                    && everReadyAfterRepair && maxErrFinal <= c.readyToleranceRpm;
            check("R6_HighRpm_EdgeCases", "TestA_cold_spinup_belt_break_50pct_loss_confirms_and_repairs",
                    testAOk,
                    String.format(Locale.US, "tConfirm=%.2fs (<=1.35s), rpmAtConfirm=%.0f, repairActive=%s, ready=%s, finalMaxErr=%.1f (tol=%.1f), bias=%.3f",
                            tConfirmed, rpmAtConfirm, core.isFaultRepairActive(), everReadyAfterRepair,
                            maxErrFinal, c.readyToleranceRpm, core.estimatedBiasU()));
            notes.append(String.format(Locale.US, ", coldBreak=%.2fs", tConfirmed));
        }

        // --- 6h. Test B: Healthy cold spinup (0 -> 1800 RPM, feeding = false) -> 0 false faults ---
        {
            RobotSpec z = makeZaganosSpec();
            FsaShooterCore.Config c = synthesizeTunarConfig(z, true);
            FsaShooterCore core = new FsaShooterCore(c);
            double target = 1800.0;
            core.setTargetRpm(target);

            int delaySteps = (int) Math.round(z.lPlant / DT_SUB);
            double[] pRing = new double[delaySteps + 1];
            int pIdx = 0;
            double w = 0.0, posTicks = 0.0, pCmd = 0.0;
            Random rng = new Random(6008L);

            double t = 0.0, dt = 0.024;
            boolean everFault = false, everRepair = false, everReady = false;
            double peakFaultProb = 0.0;
            while (t < 4.00) {
                for (int s = 0; s < 24; s++) {
                    double pDel = pRing[pIdx];
                    pRing[pIdx] = pCmd;
                    pIdx = (pIdx + 1) % pRing.length;
                    double u12 = pDel * 11.4 / NOM_V;
                    double dw = pDel <= 1e-4 ? (-w / z.tau) : z.b0 * (u12 - (z.kS + z.kV * w));
                    w = Math.max(0.0, w + dw * DT_SUB);
                    posTicks += (w / 60.0) * z.ticksPerRev * DT_SUB;
                }
                t += dt;
                double raw = Math.max(0.0, w + rng.nextGaussian() * 13.23);
                pCmd = core.update((int) Math.round(posTicks), (raw / 60.0) * z.ticksPerRev, 11.4, false, dt);
                checkFinite(pCmd, core.rpm(), core.faultProbability());
                if (core.isFaultConfirmed()) everFault = true;
                if (core.isFaultRepairActive()) everRepair = true;
                if (core.isReady()) everReady = true;
                if (core.faultProbability() > peakFaultProb) peakFaultProb = core.faultProbability();
            }
            check("R6_HighRpm_EdgeCases", "TestB_healthy_cold_spinup_0_to_1800RPM_zero_false_faults",
                    !everFault && !everRepair && everReady,
                    String.format(Locale.US, "faultConfirmed=%s, repairActive=%s, reachedReady=%s, peakFaultProb=%.3f, finalRpm=%.0f",
                            everFault, everRepair, everReady, peakFaultProb, w));
        }

        // --- 6i. Test C: Aggressive 4-ball burst + 11.0 V battery sag (feeding = true during shots) -> 0 false faults ---
        {
            RobotSpec z = makeZaganosSpec();
            FsaShooterCore.Config c = synthesizeTunarConfig(z, true);
            FsaShooterCore.Config baseCfg = synthesizeTunarConfig(z, false);
            z.ballAreaNom = calibrateBallArea(z, baseCfg);

            double dur = 3.5;
            int nSub = (int) Math.round(dur / DT_SUB) + 1;
            Random rng = new Random(6009L);
            double[] tsL = sampleLoopSchedule(rng, dur, z);
            double[] nL = generateEncoderNoise(rng, tsL, z);
            // Tight 4-ball burst with heavy 1.35x ball drag + 11.0 V battery sag dipping to 10.2 V
            List<Pulse> pulses = new ArrayList<>();
            double tFirst = 0.50;
            for (int b = 0; b < 4; b++) {
                pulses.add(new Pulse(tFirst + b * 0.210, 0.088, z.ballAreaNom * 1.35, 0.95));
            }
            double[] dbSub = buildDisturbanceArray(nSub, pulses);
            double[] vSub = new double[nSub];
            for (int i = 0; i < nSub; i++) {
                double ti = i * DT_SUB;
                double sag = (ti >= 0.40 && ti <= 1.50) ? 0.80 * Math.sin(Math.PI * (ti - 0.40) / 1.10) : 0.0;
                vSub[i] = 11.0 - sag;
            }
            boolean[] fdL = new boolean[tsL.length];
            double tLast = pulses.get(pulses.size() - 1).tOn;
            for (int i = 0; i < tsL.length; i++) {
                fdL[i] = (tsL[i] >= tFirst - 0.12) && (tsL[i] <= tLast + 0.25);
            }
            EpisodeResult ep = runEpisode(z, c, tsL, nL, vSub, dbSub, fdL, 60090L);
            int falseFaults = 0, falseRepairs = 0;
            for (boolean f : ep.faultConfirmedLoop) if (f) falseFaults++;
            for (boolean rep : ep.faultRepairLoop) if (rep) falseRepairs++;
            check("R6_HighRpm_EdgeCases", "TestC_aggressive_4ball_burst_11V_sag_feeding_zero_false_faults",
                    falseFaults == 0 && falseRepairs == 0,
                    String.format(Locale.US, "falseFaultFrames=%d, falseRepairFrames=%d over 4-ball 1.35x burst @ 11.0V->10.2V",
                            falseFaults, falseRepairs));
        }

        // --- 6j. Total Recovery simplePidfMode: cold spinup + ball shot + heavy drag + clean switch back to FSA+RecoveryFSA ---
        {
            RobotSpec z = makeZaganosSpec();
            FsaShooterCore.Config c = synthesizeTunarConfig(z, true);
            FsaShooterCore.Config baseCfg = synthesizeTunarConfig(z, false);
            z.ballAreaNom = calibrateBallArea(z, baseCfg);
            FsaShooterCore core = new FsaShooterCore(c);
            core.setSimplePidfMode(true);
            core.setTargetRpm(z.targetRpm);

            int delaySteps = (int) Math.round(z.lPlant / DT_SUB);
            double[] pRing = new double[delaySteps + 1];
            int pIdx = 0;
            double w = 0.0, posTicks = 0.0, pCmd = 0.0;
            Random rng = new Random(6010L);

            double t = 0.0, dt = 0.024;
            boolean everFaultInRec = false, readyAfterSpinup = false, readyAfterBall = false, readyUnderDrag = false;
            double minAfterBall = Double.MAX_VALUE;
            double maxErrDragTail = 0.0;

            // Phase 1 (0..6.5 s): simplePidfMode cold spinup -> ball shot @ 2.2 s -> heavy drag (+0.14 u12) @ 3.6 s
            while (t < 6.50) {
                boolean ballOn = (t >= 2.20 && t <= 2.20 + z.ballDurSec);
                double ballDrag = ballOn ? (z.ballAreaNom / z.ballDurSec) : 0.0;
                double heavyDrag = (t >= 3.60) ? (0.14 * z.b0) : 0.0;
                for (int s = 0; s < 24; s++) {
                    double pDel = pRing[pIdx];
                    pRing[pIdx] = pCmd;
                    pIdx = (pIdx + 1) % pRing.length;
                    double u12 = pDel * 11.6 / NOM_V;
                    double dw = (pDel <= 1e-4 ? (-w / z.tau) : z.b0 * (u12 - (z.kS + z.kV * w))) - ballDrag - heavyDrag;
                    w = Math.max(0.0, w + dw * DT_SUB);
                    posTicks += (w / 60.0) * z.ticksPerRev * DT_SUB;
                }
                t += dt;
                double raw = Math.max(0.0, w + rng.nextGaussian() * 8.0);
                pCmd = core.update((int) Math.round(posTicks), (raw / 60.0) * z.ticksPerRev, 11.6, ballOn, dt);
                checkFinite(pCmd, core.rpm(), core.predictedRpm(), core.integral(), core.faultProbability());

                if (core.isFaultConfirmed() || core.isFaultRepairActive()) everFaultInRec = true;
                if (t >= 1.50 && t < 2.20 && core.isReady()) readyAfterSpinup = true;
                if (t >= 2.20 && t < 2.50 && w < minAfterBall) minAfterBall = w;
                if (t >= 2.60 && t < 3.55 && core.isReady()) readyAfterBall = true;
                if (t >= 5.60) {
                    if (core.isReady()) readyUnderDrag = true;
                    maxErrDragTail = Math.max(maxErrDragTail, Math.abs(z.targetRpm - w));
                }
            }
            boolean recOk = core.isSimplePidfMode() && !everFaultInRec
                    && readyAfterSpinup && (z.targetRpm - minAfterBall) > 40.0
                    && readyAfterBall && readyUnderDrag && maxErrDragTail <= c.readyToleranceRpm + 5.0;
            check("R6_HighRpm_EdgeCases", "TotalRecovery_simplePidfMode_spinup_ball_heavyDrag_noFault",
                    recOk,
                    String.format(Locale.US, "faultInRec=%s, spinReady=%s, ballDrop=%.0f, ballReady=%s, dragReady=%s, dragTailErr=%.1f",
                            everFaultInRec, readyAfterSpinup, z.targetRpm - minAfterBall,
                            readyAfterBall, readyUnderDrag, maxErrDragTail));

            // Phase 2: clean switch back to normal FSA + RecoveryFSA (0 state bump, RecoveryFSA detects & repairs drag)
            core.setSimplePidfMode(false);
            boolean cleanReset = !core.isSimplePidfMode() && Math.abs(core.integral()) < 1e-12;
            boolean normalReadyAfterSwitch = false;
            double maxErrNormalTail = 0.0;
            double tBack = 0.0;
            while (tBack < 4.50) {
                for (int s = 0; s < 24; s++) {
                    double pDel = pRing[pIdx];
                    pRing[pIdx] = pCmd;
                    pIdx = (pIdx + 1) % pRing.length;
                    double u12 = pDel * 11.6 / NOM_V;
                    // Nominal healthy plant after switching back to normal mode
                    double dw = pDel <= 1e-4 ? (-w / z.tau) : z.b0 * (u12 - (z.kS + z.kV * w));
                    w = Math.max(0.0, w + dw * DT_SUB);
                    posTicks += (w / 60.0) * z.ticksPerRev * DT_SUB;
                }
                tBack += dt;
                double raw = Math.max(0.0, w + rng.nextGaussian() * 8.0);
                pCmd = core.update((int) Math.round(posTicks), (raw / 60.0) * z.ticksPerRev, 11.6, false, dt);
                checkFinite(pCmd, core.rpm(), core.predictedRpm(), core.integral(), core.faultProbability());
                if (tBack >= 1.00 && core.isReady()) normalReadyAfterSwitch = true;
                if (tBack >= 3.50) maxErrNormalTail = Math.max(maxErrNormalTail, Math.abs(z.targetRpm - w));
            }
            check("R6_HighRpm_EdgeCases", "TotalRecovery_clean_switch_back_to_normal_FSA",
                    cleanReset && normalReadyAfterSwitch && maxErrNormalTail <= c.readyToleranceRpm + 5.0,
                    String.format(Locale.US, "cleanReset=%s, ready=%s, normalTailErr=%.1f",
                            cleanReset, normalReadyAfterSwitch, maxErrNormalTail));
            notes.append(String.format(Locale.US, ", recDragErr=%.1fRPM", maxErrDragTail));
        }

        // --- 6k. Head-to-head Sabotaged-FF FAULT_TEST (kS*0.60, kV*0.65, b0*0.65): RecoveryFSA vs Simple PIDF ---
        {
            RobotSpec z = makeZaganosSpec();
            FsaShooterCore.Config healthyCfg = synthesizeTunarConfig(z, true);
            FsaShooterCore.Config badCfg = healthyCfg.copy();
            badCfg.kS *= 0.60;
            badCfg.kV *= 0.65;
            badCfg.plantAccel *= 0.65;
            badCfg.faultAutoRepairEnabled = true;
            badCfg.faultConfirmSec = 1.0;

            double testRpm = 1200.0;
            double durSec = 3.50;
            double dt = 0.024;
            int delaySteps = (int) Math.round(z.lPlant / DT_SUB);

            // Sub-phase 1: RecoveryFSA
            FsaShooterCore recCore = new FsaShooterCore(badCfg.copy());
            recCore.setSimplePidfMode(false);
            recCore.setTargetRpm(testRpm);
            double[] pRing1 = new double[delaySteps + 1];
            int pIdx1 = 0;
            double w1 = 0.0, pos1 = 0.0, pCmd1 = 0.0, t1 = 0.0;
            double recConfirmSec = Double.NaN, recMaxOver = 0.0, recTailSum = 0.0;
            int recTailCnt = 0;
            boolean recReady = false;
            Random rng1 = new Random(6011L);
            while (t1 < durSec) {
                for (int s = 0; s < 24; s++) {
                    double pDel = pRing1[pIdx1];
                    pRing1[pIdx1] = pCmd1;
                    pIdx1 = (pIdx1 + 1) % pRing1.length;
                    double u12 = pDel * 11.8 / NOM_V;
                    double dw = pDel <= 1e-4 ? (-w1 / z.tau) : z.b0 * (u12 - (z.kS + z.kV * w1));
                    w1 = Math.max(0.0, w1 + dw * DT_SUB);
                    pos1 += (w1 / 60.0) * z.ticksPerRev * DT_SUB;
                }
                t1 += dt;
                double raw = Math.max(0.0, w1 + rng1.nextGaussian() * 8.0);
                pCmd1 = recCore.update((int) Math.round(pos1), (raw / 60.0) * z.ticksPerRev, 11.8, false, dt);
                checkFinite(pCmd1, recCore.rpm(), recCore.estimatedBiasU());
                if (Double.isNaN(recConfirmSec) && recCore.isFaultRepairActive()) recConfirmSec = t1;
                double over = Math.max(0.0, w1 - testRpm);
                if (over > recMaxOver) recMaxOver = over;
                if (t1 >= 0.40 && recCore.isReady()) recReady = true;
                if (t1 >= 2.90) { recTailSum += Math.abs(testRpm - w1); recTailCnt++; }
            }
            double recFinalErr = recTailSum / Math.max(1, recTailCnt);

            // Sub-phase 2: Simple PIDF
            FsaShooterCore pidfCore = new FsaShooterCore(badCfg.copy());
            pidfCore.setSimplePidfMode(true);
            pidfCore.setTargetRpm(testRpm);
            double[] pRing2 = new double[delaySteps + 1];
            int pIdx2 = 0;
            double w2 = 0.0, pos2 = 0.0, pCmd2 = 0.0, t2 = 0.0;
            double pidfSettleSec = Double.NaN, pidfSettledSince = Double.NaN, pidfMaxOver = 0.0, pidfTailSum = 0.0;
            int pidfTailCnt = 0;
            boolean pidfReady = false;
            Random rng2 = new Random(6011L);
            while (t2 < durSec) {
                for (int s = 0; s < 24; s++) {
                    double pDel = pRing2[pIdx2];
                    pRing2[pIdx2] = pCmd2;
                    pIdx2 = (pIdx2 + 1) % pRing2.length;
                    double u12 = pDel * 11.8 / NOM_V;
                    double dw = pDel <= 1e-4 ? (-w2 / z.tau) : z.b0 * (u12 - (z.kS + z.kV * w2));
                    w2 = Math.max(0.0, w2 + dw * DT_SUB);
                    pos2 += (w2 / 60.0) * z.ticksPerRev * DT_SUB;
                }
                t2 += dt;
                double raw = Math.max(0.0, w2 + rng2.nextGaussian() * 8.0);
                pCmd2 = pidfCore.update((int) Math.round(pos2), (raw / 60.0) * z.ticksPerRev, 11.8, false, dt);
                checkFinite(pCmd2, pidfCore.rpm(), pidfCore.integral());
                double over = Math.max(0.0, w2 - testRpm);
                if (over > pidfMaxOver) pidfMaxOver = over;
                if (t2 >= 0.25 && pidfCore.isReady()) pidfReady = true;
                if (Math.abs(testRpm - w2) <= badCfg.readyToleranceRpm) {
                    if (Double.isNaN(pidfSettledSince)) pidfSettledSince = t2;
                    if (Double.isNaN(pidfSettleSec) && (t2 - pidfSettledSince) >= 0.15) pidfSettleSec = pidfSettledSince;
                } else {
                    pidfSettledSince = Double.NaN;
                    pidfSettleSec = Double.NaN;
                }
                if (t2 >= 2.90) { pidfTailSum += Math.abs(testRpm - w2); pidfTailCnt++; }
            }
            double pidfFinalErr = pidfTailSum / Math.max(1, pidfTailCnt);

            System.out.printf(Locale.US,
                    "| SabotagedFF_1200RPM | RecFSA: conf=%.2fs err=%.1fRPM ov=+%.1f rdy=%s | PIDF: set=%.2fs err=%.1fRPM ov=+%.1f rdy=%s | n/a | n/a | n/a | n/a | n/a | 0 |%n",
                    recConfirmSec, recFinalErr, recMaxOver, recReady ? "Y" : "N",
                    pidfSettleSec, pidfFinalErr, pidfMaxOver, pidfReady ? "Y" : "N");

            boolean sabOk = !Double.isNaN(recConfirmSec) && recConfirmSec >= 0.95 && recConfirmSec <= 2.00
                    && recReady && recFinalErr < badCfg.readyToleranceRpm
                    && pidfReady && pidfFinalErr < badCfg.readyToleranceRpm
                    && !Double.isNaN(pidfSettleSec);
            check("R6_HighRpm_EdgeCases", "SabotagedFF_HeadToHead_RecoveryFSA_vs_SimplePIDF",
                    sabOk,
                    String.format(Locale.US,
                            "RecFSA(conf=%.2fs err=%.1fRPM ov=+%.1f rdy=%s) vs PIDF(set=%.2fs err=%.1fRPM ov=+%.1f rdy=%s)",
                            recConfirmSec, recFinalErr, recMaxOver, recReady,
                            pidfSettleSec, pidfFinalErr, pidfMaxOver, pidfReady));
        }

        return notes.toString();
    }

    // ==================== R7: Coarse 28 CPR Quantized Encoder Suite ====================
    private static final class Quant28Metrics {
        double recAllMedMs;
        double recB4MedMs;
        double b4PreSagMeanRpm;
        double overshootMeanRpm;
        double calmPowStd;
        int falseFaultFrames;
    }

    private static double[] measureQuantized28Noise(RobotSpec r, double velWinSec) {
        Random rng = new Random(28001L);
        double dur = 8.0;
        int nSub = (int) Math.round(dur / DT_SUB) + 1;
        int winSub = Math.max(1, (int) Math.round(velWinSec / DT_SUB));
        int[] intPos = new int[nSub];
        double pos = 0.0;
        double phi0 = rng.nextDouble() * 2.0 * Math.PI;
        double fRev = Math.max(10.0, r.targetRpm / 60.0);
        for (int s = 0; s < nSub; s++) {
            double t = s * DT_SUB;
            // Realistic slight belt/shaft speed ripple (~6 RPM) integrated into integer 28 CPR ticks
            double wInst = r.targetRpm + 6.0 * Math.sin(2.0 * Math.PI * fRev * t + phi0);
            pos += (wInst / 60.0) * r.ticksPerRev * DT_SUB;
            intPos[s] = (int) Math.floor(pos);
        }
        double[] ts = sampleLoopSchedule(rng, dur, r);
        double tauF = 0.028;
        double f = r.targetRpm;
        List<Double> rawTail = new ArrayList<>(), filtTail = new ArrayList<>();
        for (int i = 0; i < ts.length; i++) {
            int sub = Math.min(nSub - 1, (int) Math.round(ts[i] / DT_SUB));
            int prevSub = Math.max(0, sub - winSub);
            double span = Math.max(DT_SUB, (sub - prevSub) * DT_SUB);
            double velTicks = (intPos[sub] - intPos[prevSub]) / span;
            double rawRpm = velTicks * 60.0 / r.ticksPerRev;
            double dt = i > 0 ? (ts[i] - ts[i - 1]) : r.dtMean;
            if (dt > 0.0 && dt < 0.10) {
                f += (dt / (tauF + dt)) * (rawRpm - f);
            } else {
                f = rawRpm;
            }
            if (ts[i] >= 1.0) {
                rawTail.add(rawRpm);
                filtTail.add(f);
            }
        }
        return new double[]{std(rawTail), std(filtTail)};
    }

    private static EpisodeResult runQuantized28Episode(
            RobotSpec r, FsaShooterCore.Config cfg, double velWinSec, double[] tsLoop,
            double[] vTrueSub, double[] dBallSub, boolean[] feedingLoop, long seed) {
        int nSub = vTrueSub.length;
        int delaySteps = (int) Math.round(r.lPlant / DT_SUB);
        int winSub = Math.max(1, (int) Math.round(velWinSec / DT_SUB));
        double v0 = vTrueSub[0];
        double uEq0 = r.kS + r.kV * r.targetRpm;
        double pInit = clip(uEq0 * NOM_V / v0, 0.0, 1.0);

        double[] pBuf = new double[nSub + delaySteps + 10];
        Arrays.fill(pBuf, pInit);

        // Pre-history ring for integer ticks before t=0: zeroIdx corresponds to t = 0.000 s
        int zeroIdx = winSub + 5;
        int[] intPosAll = new int[nSub + zeroIdx + 2];
        double ticksPerSubInit = (r.targetRpm / 60.0) * r.ticksPerRev * DT_SUB;
        for (int k = 0; k <= zeroIdx; k++) {
            intPosAll[k] = (int) Math.floor((k - zeroIdx) * ticksPerSubInit);
        }
        double posTicks = 0.0;

        FsaShooterCore core = new FsaShooterCore(cfg.copy());
        core.setTargetRpm(r.targetRpm);

        // Pre-fill controller history naturally at nominal speed
        double w = r.targetRpm;
        double pCmd = pInit;
        int preSteps = Math.max(10, (int) Math.ceil(0.30 / r.dtMean));
        double prePos = -preSteps * (w / 60.0) * r.ticksPerRev * r.dtMean;
        for (int k = 0; k < preSteps; k++) {
            prePos += (w / 60.0) * r.ticksPerRev * r.dtMean;
            pCmd = core.update((int) Math.floor(prePos), (w / 60.0) * r.ticksPerRev, v0, false, r.dtMean);
            checkFinite(pCmd, core.rpm(), core.predictedRpm(), core.ballProbability(), core.faultProbability());
        }

        Random rng = new Random(seed);
        double phi0 = rng.nextDouble() * 2.0 * Math.PI;
        double fRev = Math.max(10.0, r.targetRpm / 60.0);
        double polledV = v0;
        double lastVoltPollSec = -1.0;

        int mLoops = tsLoop.length;
        double[] wAtSub = new double[nSub];
        wAtSub[0] = w;
        double[] powLoop = new double[mLoops];
        double[] pBallLoop = new double[mLoops];
        boolean[] faultLoop = new boolean[mLoops];
        boolean[] repairLoop = new boolean[mLoops];

        int curSub = 0;
        for (int i = 0; i < mLoops; i++) {
            double tI = tsLoop[i];
            int targetSub = Math.min(nSub - 1, (int) Math.round(tI / DT_SUB));
            while (curSub < targetSub) {
                pBuf[curSub + delaySteps] = pCmd;
                double pDel = pBuf[curSub];
                double vMotor = vTrueSub[curSub];
                double dw;
                if (pDel <= 1e-4) {
                    dw = -w / r.tau - dBallSub[curSub];
                } else {
                    double u12 = pDel * vMotor / NOM_V;
                    dw = r.b0 * (u12 - (r.kS + r.kV * w)) - dBallSub[curSub];
                }
                w = Math.max(0.0, w + dw * DT_SUB);
                double wEnc = Math.max(0.0, w + 6.0 * Math.sin(2.0 * Math.PI * fRev * (curSub * DT_SUB) + phi0));
                posTicks += (wEnc / 60.0) * r.ticksPerRev * DT_SUB;
                curSub++;
                intPosAll[zeroIdx + curSub] = (int) Math.floor(posTicks);
                wAtSub[curSub] = w;
            }
            int idxNow = zeroIdx + curSub;
            int dTicks = intPosAll[idxNow] - intPosAll[idxNow - winSub];
            double hubVelTicks = dTicks / (winSub * DT_SUB);

            double dt = i > 0 ? (tsLoop[i] - tsLoop[i - 1]) : r.dtMean;
            if (lastVoltPollSec < 0.0 || tI - lastVoltPollSec >= 0.050) {
                polledV = vTrueSub[curSub] + rng.nextGaussian() * 0.06;
                lastVoltPollSec = tI;
            }
            pCmd = core.update(intPosAll[idxNow], hubVelTicks, polledV, feedingLoop[i], dt);
            checkFinite(pCmd, core.rpm(), core.rawRpm(), core.predictedRpm(),
                    core.ballProbability(), core.faultProbability(), core.estimatedBiasU(), core.estimatedAccel());

            powLoop[i] = core.power();
            pBallLoop[i] = core.ballProbability();
            faultLoop[i] = core.isFaultConfirmed();
            repairLoop[i] = core.isFaultRepairActive();
        }
        return new EpisodeResult(wAtSub, powLoop, pBallLoop, faultLoop, repairLoop);
    }

    private static Quant28Metrics evaluateQuantized28(
            RobotSpec r, FsaShooterCore.Config cfg, double velWinSec, long seedBase) {
        Random rng = new Random(seedBase);
        double burstDur = 2.6;
        int nSubBurst = (int) Math.round(burstDur / DT_SUB) + 1;
        double tolRpm = 25.0;

        List<Double> allRec = new ArrayList<>();
        List<Double> b4Rec = new ArrayList<>();
        List<Double> b4PreSags = new ArrayList<>();
        List<Double> maxOvs = new ArrayList<>();
        int falseFaults = 0;

        for (int b = 0; b < N_BURSTS; b++) {
            double[] tsL = sampleLoopSchedule(rng, burstDur, r);
            double tFirst = 0.55 + (-0.03 + 0.06 * rng.nextDouble());
            List<Pulse> pulses = samplePulses(rng, r, tFirst, 4);
            double[] vSub = generateBatteryTrue(rng, nSubBurst, burstDur, true, pulses);
            double[] dbSub = buildDisturbanceArray(nSubBurst, pulses);
            boolean[] fdL = new boolean[tsL.length];
            double tLast = pulses.get(pulses.size() - 1).tOn;
            for (int i = 0; i < tsL.length; i++) {
                fdL[i] = (tsL[i] >= tFirst - 0.15) && (tsL[i] <= tLast + 0.30);
            }

            EpisodeResult ep = runQuantized28Episode(r, cfg, velWinSec, tsL, vSub, dbSub, fdL, seedBase + 100L + b);
            for (boolean f : ep.faultConfirmedLoop) if (f) falseFaults++;

            int iB4Pre = Math.min(nSubBurst - 1, Math.max(0, (int) Math.round(tLast / DT_SUB)));
            b4PreSags.add(Math.max(0.0, r.targetRpm - ep.wTrueSub[iB4Pre]));

            for (int bi = 0; bi < pulses.size(); bi++) {
                Pulse p = pulses.get(bi);
                boolean isLast = (bi == pulses.size() - 1);
                double tEnd = isLast ? Math.min(tsL[tsL.length - 1], p.tOn + 0.900) : pulses.get(bi + 1).tOn;
                double winMs = (tEnd - p.tOn) * 1000.0;

                int iDip0 = Math.min(nSubBurst - 1, (int) Math.round((p.tOn + 0.025) / DT_SUB));
                int iDip1 = Math.min(nSubBurst, (int) Math.round(Math.min(tEnd, p.tOn + Math.max(0.145, p.dur + r.lPlant + 0.04)) / DT_SUB));
                int iEnd = Math.min(nSubBurst, (int) Math.round(tEnd / DT_SUB));
                double recT = winMs;
                if (iDip1 > iDip0) {
                    int iMin = iDip0;
                    for (int k = iDip0 + 1; k < iDip1; k++) {
                        if (ep.wTrueSub[k] < ep.wTrueSub[iMin]) iMin = k;
                    }
                    for (int ik = iMin; ik < iEnd; ik++) {
                        if (Math.abs(ep.wTrueSub[ik] - r.targetRpm) <= tolRpm) {
                            int iTailEnd = isLast ? Math.min(iEnd, ik + 55) : iEnd;
                            boolean ok = true;
                            for (int kt = ik; kt < iTailEnd; kt++) {
                                if (Math.abs(ep.wTrueSub[kt] - r.targetRpm) > tolRpm + 8.0) { ok = false; break; }
                            }
                            if (ok) {
                                recT = ik - p.tOn * 1000.0;
                                break;
                            }
                        }
                    }
                }
                allRec.add(recT);
                if (isLast) b4Rec.add(recT);
            }

            int i0 = (int) Math.round(pulses.get(0).tOn / DT_SUB);
            int i1Ov = Math.min(nSubBurst, (int) Math.round((tLast + 0.50) / DT_SUB));
            double maxW = r.targetRpm;
            for (int k = i0; k < i1Ov; k++) if (ep.wTrueSub[k] > maxW) maxW = ep.wTrueSub[k];
            maxOvs.add(Math.max(0.0, maxW - r.targetRpm));
        }

        // 30 s calm hold
        int nSubCalm = (int) Math.round(CALM_SEC / DT_SUB) + 1;
        double[] tsC = sampleLoopSchedule(rng, CALM_SEC, r);
        double[] vC = generateBatteryTrue(rng, nSubCalm, CALM_SEC, false, null);
        double[] dbC = new double[nSubCalm];
        boolean[] fdC = new boolean[tsC.length];
        Arrays.fill(fdC, true);
        EpisodeResult calmEp = runQuantized28Episode(r, cfg, velWinSec, tsC, vC, dbC, fdC, seedBase + 999L);

        List<Double> calmPows = new ArrayList<>();
        for (int i = 0; i < tsC.length; i++) {
            if (tsC[i] >= 2.0) {
                calmPows.add(calmEp.powLoop[i]);
                if (calmEp.faultConfirmedLoop[i]) falseFaults++;
            }
        }

        Quant28Metrics m = new Quant28Metrics();
        m.recAllMedMs = median(allRec);
        m.recB4MedMs = median(b4Rec);
        m.b4PreSagMeanRpm = mean(b4PreSags);
        m.overshootMeanRpm = mean(maxOvs);
        m.calmPowStd = std(calmPows);
        m.falseFaultFrames = falseFaults;
        return m;
    }

    private static boolean runQuantized28ColdSpinup(RobotSpec r, FsaShooterCore.Config cfg, double velWinSec, long seed) {
        double target = Math.min(1800.0, r.targetRpm + 300.0);
        FsaShooterCore core = new FsaShooterCore(cfg.copy());
        core.setTargetRpm(target);

        int delaySteps = (int) Math.round(r.lPlant / DT_SUB);
        int winSub = Math.max(1, (int) Math.round(velWinSec / DT_SUB));
        double[] pRing = new double[delaySteps + 1];
        int pIdx = 0;
        int durSub = 4200;
        int[] intPos = new int[durSub + winSub + 5];
        double w = 0.0, posTicks = 0.0, pCmd = 0.0;
        Random rng = new Random(seed);
        double phi0 = rng.nextDouble() * 2.0 * Math.PI;
        double fRev = Math.max(10.0, target / 60.0);

        boolean everFault = false, everRepair = false, everReady = false;
        int sub = 0;
        double dt = r.dtMean;
        int stepSub = Math.max(1, (int) Math.round(dt / DT_SUB));
        while (sub + stepSub < durSub) {
            for (int s = 0; s < stepSub; s++) {
                double pDel = pRing[pIdx];
                pRing[pIdx] = pCmd;
                pIdx = (pIdx + 1) % pRing.length;
                double u12 = pDel * 11.4 / NOM_V;
                double dw = pDel <= 1e-4 ? (-w / r.tau) : r.b0 * (u12 - (r.kS + r.kV * w));
                w = Math.max(0.0, w + dw * DT_SUB);
                double wEnc = Math.max(0.0, w + 6.0 * Math.sin(2.0 * Math.PI * fRev * (sub * DT_SUB) + phi0));
                posTicks += (wEnc / 60.0) * r.ticksPerRev * DT_SUB;
                intPos[winSub + sub] = (int) Math.floor(posTicks);
                sub++;
            }
            int idxNow = winSub + sub - 1;
            double hubVelTicks = (intPos[idxNow] - intPos[idxNow - winSub]) / (winSub * DT_SUB);
            pCmd = core.update(intPos[idxNow], hubVelTicks, 11.4, false, stepSub * DT_SUB);
            checkFinite(pCmd, core.rpm(), core.rawRpm(), core.predictedRpm(), core.faultProbability());
            if (core.isFaultConfirmed()) everFault = true;
            if (core.isFaultRepairActive()) everRepair = true;
            if (core.isReady()) everReady = true;
        }
        return !everFault && !everRepair && everReady;
    }

    private static void runCoarse28CprChecks() {
        // 1. Unit check: soft quadratic deadzone zeroes chatter inside band and punches outside band
        {
            FsaShooterCore.Config cDz = new FsaShooterCore.Config();
            cDz.kS = 0.20; cDz.kV = 0.00025; cDz.kP = 0.0; cDz.kI = 0.0; cDz.kQ = 0.00020;
            cDz.qDeadzoneRpm = 15.0; cDz.deadTimeSec = 0.0; cDz.rpmFilterTauSec = 0.0;
            cDz.ticksPerRev = 28.0; cDz.ballDetectionEnabled = false;
            FsaShooterCore core = new FsaShooterCore(cDz);
            core.setTargetRpm(1400.0);
            double ffExact = cDz.kS + cDz.kV * 1400.0; // 0.55
            double pInside = core.update(0, (1390.0 / 60.0) * 28.0, 12.0, false, 0.024); // err=+10 <= 15
            double pOutside = core.update(10, (1360.0 / 60.0) * 28.0, 12.0, false, 0.024); // err=+40 -> qErr=+25
            double expOutside = ffExact + cDz.kQ * 25.0 * 25.0; // 0.55 + 0.125 = 0.675
            checkFinite(pInside, pOutside);
            check("R7_Coarse28CPR", "qDeadzoneRpm_soft_deadzone_exact_inside_and_outside_band",
                    Math.abs(pInside - ffExact) < 1e-9 && Math.abs(pOutside - expOutside) < 1e-9,
                    String.format(Locale.US, "inside=%.5f (ff=%.5f), outside=%.5f (exp=%.5f)",
                            pInside, ffExact, pOutside, expOutside));
        }

        // 2. 28 CPR quantized flywheels across 43 RPM/tick (50 ms window) and 77 RPM/tick (28 ms window),
        //    covering both nominal-inertia (b0=4463) and heavy low-b0 (b0=2200) flywheels.
        //    Note: a boxcar firmware velocity window of width T_win adds 0.5*T_win transport delay, which
        //    ShooterTunar's Stage-2 pulse-ID measures directly as part of total deadTimeSec.
        RobotSpec[] specs = new RobotSpec[]{
                new RobotSpec("R7a_28CPR_43RpmTick_Nom", 4463.0, 0.79, 0.2628, 2.81e-4,
                        1403.0, 105.0, 0.078, 0.024, 0.003, 0.016, 0.036, 0.038, 1.0, 28.0),
                new RobotSpec("R7b_28CPR_77RpmTick_Nom", 4463.0, 0.79, 0.2628, 2.81e-4,
                        1416.0, 105.0, 0.078, 0.024, 0.003, 0.016, 0.036, 0.038, 1.0, 28.0),
                new RobotSpec("R7c_28CPR_77RpmTick_Heavy", 2200.0, 1.60, 0.18, 2.1e-4,
                        2030.0, 55.0, 0.070, 0.024, 0.003, 0.016, 0.036, 0.038, 1.0, 28.0)
        };
        double[] velWins = new double[]{0.050, 0.028, 0.028};

        for (int idx = 0; idx < specs.length; idx++) {
            RobotSpec r = specs[idx];
            double velWin = velWins[idx];
            double rpmPerTick = (60.0 / r.ticksPerRev) / velWin;
            double[] ns = measureQuantized28Noise(r, velWin);
            double noiseRaw = ns[0], noiseFilt = ns[1];

            // Include +0.5*velWin firmware window lag in synthesized deadTimeSec (as Stage-2 pulse-ID measures)
            RobotSpec rId = new RobotSpec(r.name, r.b0, r.tau, r.kS, r.kV, r.targetRpm, r.targetDropRpm,
                    r.ballDurSec, r.dtMean, r.dtStd, r.dtMin, r.dtMax, r.lPlant + 0.5 * velWin, r.noiseMult, r.ticksPerRev);
            FsaShooterCore.Config oldCfg = synthesizeTunarConfigFromNoise(rId, noiseRaw, noiseFilt, true, true);
            FsaShooterCore.Config newCfg = synthesizeTunarConfigFromNoise(rId, noiseRaw, noiseFilt, true, false);
            FsaShooterCore.Config calCfg = synthesizeTunarConfigFromNoise(rId, noiseRaw, noiseFilt, false, false);
            r.ballAreaNom = calibrateBallArea(r, calCfg);

            long seed = 282800L + idx * 1000L;
            Quant28Metrics mOld = evaluateQuantized28(r, oldCfg, velWin, seed);
            Quant28Metrics mNew = evaluateQuantized28(r, newCfg, velWin, seed);
            boolean spinupOk = runQuantized28ColdSpinup(r, newCfg, velWin, seed + 77L);

            System.out.printf(Locale.US,
                    "| %s (%.1f RPM/tk, nF=%.1f) | OLD: %.1fms (B4=%.1fms, sag=%.1f, pStd=%.4f, kP=%.5f, kQ=%.6f) | NEW: %.1fms (B4=%.1fms, sag=%.1f, pStd=%.4f, kP=%.5f, kQ=%.6f, qDz=%.1f, tau=%.3f) | n/a | +%.1f RPM | %.4f | n/a | n/a | %d |%n",
                    r.name, rpmPerTick, noiseFilt,
                    mOld.recAllMedMs, mOld.recB4MedMs, mOld.b4PreSagMeanRpm, mOld.calmPowStd, oldCfg.kP, oldCfg.kQ,
                    mNew.recAllMedMs, mNew.recB4MedMs, mNew.b4PreSagMeanRpm, mNew.calmPowStd, newCfg.kP, newCfg.kQ, newCfg.qDeadzoneRpm, newCfg.rpmFilterTauSec,
                    mNew.overshootMeanRpm, mNew.calmPowStd, mNew.falseFaultFrames);

            boolean severeBeat = (idx == 0)
                    || (mNew.recB4MedMs < mOld.recB4MedMs - 40.0 && mNew.b4PreSagMeanRpm < mOld.b4PreSagMeanRpm * 0.65);
            check(r.name, "coarse_28CPR_4ball_recovery_fast_and_no_cumulative_sag",
                    mNew.recAllMedMs < 215.0 && mNew.recB4MedMs < 220.0 && mNew.b4PreSagMeanRpm < 25.0
                            && mNew.recB4MedMs <= mOld.recB4MedMs && severeBeat,
                    String.format(Locale.US, "NEW rec=%.1fms B4=%.1fms preB4Sag=%.1fRPM vs OLD rec=%.1fms B4=%.1fms preB4Sag=%.1fRPM",
                            mNew.recAllMedMs, mNew.recB4MedMs, mNew.b4PreSagMeanRpm,
                            mOld.recAllMedMs, mOld.recB4MedMs, mOld.b4PreSagMeanRpm));
            double chatterLimit = r.b0 < 3000.0 ? 0.080 : 0.060;
            check(r.name, "coarse_28CPR_calm_chatter_bounded_no_limit_cycle",
                    mNew.calmPowStd < chatterLimit,
                    String.format(Locale.US, "calmPowStd=%.4f < %.3f (kP=%.5f, kQ=%.6f, qDz=%.1f, tau=%.3f)",
                            mNew.calmPowStd, chatterLimit, newCfg.kP, newCfg.kQ, newCfg.qDeadzoneRpm, newCfg.rpmFilterTauSec));
            check(r.name, "coarse_28CPR_zero_false_faults_in_burst_calm_and_cold_spinup",
                    mNew.falseFaultFrames == 0 && spinupOk,
                    String.format(Locale.US, "burstCalmFalseFaults=%d, coldSpinupReadyAndZeroFault=%s, readyTol=%.1f",
                            mNew.falseFaultFrames, spinupOk, newCfg.readyToleranceRpm));
        }
    }

    // ==================== JSON Persistence & 2-Stage Tunar Round-Trip ====================
    private static void runJsonPersistenceChecks() {
        // 1. Full 21-field + schemaVersion toJson <-> fromJson round-trip (with unknown key & invalid number guard)
        FsaShooterCore.Config orig = new FsaShooterCore.Config();
        orig.schemaVersion = 1;
        orig.kS = 0.2415;
        orig.kV = 0.0002975;
        orig.kP = 0.00236;
        orig.kI = 0.00051;
        orig.kQ = 0.000185;
        orig.qDeadzoneRpm = 12.5;
        orig.iZoneRpm = 42.5;
        orig.deadTimeSec = 0.0535;
        orig.plantAccel = 4462.5;
        orig.coastTauSec = 0.79;
        orig.rpmFilterTauSec = 0.028;
        orig.readyToleranceRpm = 24.0;
        orig.readySettleSec = 0.045;
        orig.maxRpm = 3000.0;
        orig.noiseStdRpm = 13.7;
        orig.expectedBallDropRpm = 0.0;
        orig.ballDropCalibRpm = 0.0;
        orig.ballDurationSec = 0.080;
        orig.ballDetectionEnabled = true;
        orig.faultAutoRepairEnabled = true;
        orig.faultConfirmSec = 1.0;

        String json = orig.toJson();
        FsaShooterCore.Config parsed = FsaShooterCore.fromJson(json);
        boolean exactMatch = parsed.isLoadedFromJson() && configsEqual(orig, parsed);
        check("JSON_Persistence", "toJson_fromJson_20_field_round_trip", exactMatch,
                "status=" + parsed.loadStatus() + ", schemaVersion=" + parsed.schemaVersion);

        // Unknown key ignored + non-finite optional key falls back to default
        FsaShooterCore.Config defs = new FsaShooterCore.Config();
        String withExtraAndBadOpt = json.replace("\"noiseStdRpm\": " + orig.noiseStdRpm,
                "\"unknownKey\": 999,\n  \"noiseStdRpm\": NaN");
        FsaShooterCore.Config guarded = FsaShooterCore.fromJson(withExtraAndBadOpt);
        boolean guardOk = guarded.isLoadedFromJson()
                && Math.abs(guarded.noiseStdRpm - defs.noiseStdRpm) < 1e-12
                && Math.abs(guarded.kS - orig.kS) < 1e-12
                && Math.abs(guarded.kV - orig.kV) < 1e-12
                && Math.abs(guarded.plantAccel - orig.plantAccel) < 1e-12;
        check("JSON_Persistence", "unknown_keys_ignored_and_non_finite_optional_falls_back", guardOk,
                String.format(Locale.US, "noiseStd=%.2f (def=%.2f), kS=%.4f", guarded.noiseStdRpm, defs.noiseStdRpm, guarded.kS));

        // Backward-compatible legacy JSON without qDeadzoneRpm falls back cleanly to 0.0
        String legacyNoQDz = json.replace("  \"qDeadzoneRpm\": " + orig.qDeadzoneRpm + ",\n", "");
        FsaShooterCore.Config legacyParsed = FsaShooterCore.fromJson(legacyNoQDz);
        check("JSON_Persistence", "legacy_json_without_qDeadzoneRpm_defaults_to_zero",
                legacyParsed.isLoadedFromJson() && close(legacyParsed.qDeadzoneRpm, 0.0)
                        && close(legacyParsed.kQ, orig.kQ),
                String.format(Locale.US, "status=%s, qDeadzoneRpm=%.2f", legacyParsed.loadStatus(), legacyParsed.qDeadzoneRpm));

        // Strict JSON validation: reject empty {}, missing/NaN core keys, wrong schemaVersion, invalid bounds
        FsaShooterCore.Config emptyObj = FsaShooterCore.fromJson("{}");
        FsaShooterCore.Config badCoreKs = FsaShooterCore.fromJson(json.replace("\"kS\": " + orig.kS, "\"kS\": NaN"));
        FsaShooterCore.Config badCoreKv = FsaShooterCore.fromJson(json.replace("\"kV\": " + orig.kV, "\"kV\": 0.0"));
        FsaShooterCore.Config badSchema = FsaShooterCore.fromJson(json.replace("\"schemaVersion\": 1", "\"schemaVersion\": 99"));
        FsaShooterCore.Config badBound = FsaShooterCore.fromJson(json.replace("\"coastTauSec\": " + orig.coastTauSec, "\"coastTauSec\": 0.0"));
        FsaShooterCore.Config badQDz = FsaShooterCore.fromJson(json.replace("\"qDeadzoneRpm\": " + orig.qDeadzoneRpm, "\"qDeadzoneRpm\": -5.0"));
        boolean strictRejectOk = !emptyObj.isLoadedFromJson() && emptyObj.loadStatus().startsWith("parse error")
                && !badCoreKs.isLoadedFromJson() && close(badCoreKs.kS, defs.kS)
                && !badCoreKv.isLoadedFromJson()
                && !badSchema.isLoadedFromJson()
                && !badBound.isLoadedFromJson()
                && !badQDz.isLoadedFromJson();
        check("JSON_Persistence", "strict_fromJson_rejects_empty_and_corrupt_core_keys", strictRejectOk,
                String.format(Locale.US, "empty=%s badKs=%s badKv=%s badSchema=%s badBound=%s badQDz=%s",
                        emptyObj.loadStatus(), badCoreKs.loadStatus(), badCoreKv.loadStatus(),
                        badSchema.loadStatus(), badBound.loadStatus(), badQDz.loadStatus()));

        File tmpDir = null;
        try {
            tmpDir = Files.createTempDirectory("shooter-tunar-json-test").toFile();

            // 2. Missing file safety
            File missing = new File(tmpDir, "does_not_exist/shooter_tunar.json");
            FsaShooterCore.Config missCfg = FsaShooterCore.loadFromFile(missing.getAbsolutePath());
            check("JSON_Persistence", "missing_file_returns_defaults_safely",
                    missCfg != null && !missCfg.isLoadedFromJson() && Math.abs(missCfg.kV - defs.kV) < 1e-12,
                    "status=" + (missCfg == null ? "null" : missCfg.loadStatus()));

            // 3. Corrupt file safety
            File corrupt = new File(tmpDir, "corrupt.json");
            try (OutputStreamWriter w = new OutputStreamWriter(
                    new FileOutputStream(corrupt), StandardCharsets.UTF_8)) {
                w.write("not a valid json payload !!!");
            }
            FsaShooterCore.Config corruptCfg = FsaShooterCore.loadFromFile(corrupt.getAbsolutePath());
            check("JSON_Persistence", "corrupt_file_returns_defaults_safely",
                    corruptCfg != null && !corruptCfg.isLoadedFromJson() && Math.abs(corruptCfg.kP - defs.kP) < 1e-12,
                    "status=" + (corruptCfg == null ? "null" : corruptCfg.loadStatus()));

            // 4. Atomic saveToFile + loadFromFile creating nested parent dir with no leftover .tmp
            File target = new File(new File(tmpDir, "nested/zaganos"), "shooter_tunar.json");
            boolean saved1 = FsaShooterCore.saveToFile(target.getAbsolutePath(), orig);
            File leftoverTmp = new File(target.getPath() + ".tmp");
            FsaShooterCore.Config loaded1 = FsaShooterCore.loadFromFile(target.getAbsolutePath());
            check("JSON_Persistence", "atomic_save_and_load_round_trip",
                    saved1 && target.exists() && !leftoverTmp.exists()
                            && loaded1.isLoadedFromJson() && configsEqual(orig, loaded1),
                    String.format(Locale.US, "saved=%s, tmpLeft=%s, status=%s",
                            saved1, leftoverTmp.exists(), loaded1.loadStatus()));

            // 5. Partial Stage-2 BallTunar update preserves ALL Stage-1 gains
            loaded1.expectedBallDropRpm = 118.5;
            loaded1.ballDropCalibRpm = 1200.0;
            loaded1.ballDurationSec = 0.074;
            boolean saved2 = FsaShooterCore.saveToFile(target.getAbsolutePath(), loaded1);
            FsaShooterCore.Config loaded2 = FsaShooterCore.loadFromFile(target.getAbsolutePath());
            boolean stage1Preserved = loaded2.isLoadedFromJson()
                    && loaded2.schemaVersion == orig.schemaVersion
                    && close(loaded2.kS, orig.kS)
                    && close(loaded2.kV, orig.kV)
                    && close(loaded2.kP, orig.kP)
                    && close(loaded2.kI, orig.kI)
                    && close(loaded2.kQ, orig.kQ)
                    && close(loaded2.qDeadzoneRpm, orig.qDeadzoneRpm)
                    && close(loaded2.iZoneRpm, orig.iZoneRpm)
                    && close(loaded2.deadTimeSec, orig.deadTimeSec)
                    && close(loaded2.plantAccel, orig.plantAccel)
                    && close(loaded2.coastTauSec, orig.coastTauSec)
                    && close(loaded2.rpmFilterTauSec, orig.rpmFilterTauSec)
                    && close(loaded2.readyToleranceRpm, orig.readyToleranceRpm)
                    && close(loaded2.readySettleSec, orig.readySettleSec)
                    && close(loaded2.maxRpm, orig.maxRpm)
                    && close(loaded2.noiseStdRpm, orig.noiseStdRpm)
                    && loaded2.ballDetectionEnabled == orig.ballDetectionEnabled
                    && loaded2.faultAutoRepairEnabled == orig.faultAutoRepairEnabled
                    && close(loaded2.faultConfirmSec, orig.faultConfirmSec);
            boolean stage2Updated = close(loaded2.expectedBallDropRpm, 118.5)
                    && close(loaded2.ballDropCalibRpm, 1200.0)
                    && close(loaded2.ballDurationSec, 0.074);
            check("JSON_Persistence", "stage2_ball_update_preserves_all_stage1_gains",
                    saved2 && !leftoverTmp.exists() && stage1Preserved && stage2Updated,
                    String.format(Locale.US, "saved2=%s, stage1Preserved=%s, drop=%.1f@%.0f dur=%.3fs",
                            saved2, stage1Preserved, loaded2.expectedBallDropRpm,
                            loaded2.ballDropCalibRpm, loaded2.ballDurationSec));
        } catch (Exception e) {
            check("JSON_Persistence", "file_io_tests_completed_without_exception", false, e.toString());
        } finally {
            deleteRecursive(tmpDir);
        }
    }

    private static boolean close(double a, double b) {
        return Math.abs(a - b) <= 1e-12 * Math.max(1.0, Math.abs(b));
    }

    private static boolean configsEqual(FsaShooterCore.Config a, FsaShooterCore.Config b) {
        return a.schemaVersion == b.schemaVersion
                && close(a.kS, b.kS)
                && close(a.kV, b.kV)
                && close(a.kP, b.kP)
                && close(a.kI, b.kI)
                && close(a.kQ, b.kQ)
                && close(a.qDeadzoneRpm, b.qDeadzoneRpm)
                && close(a.iZoneRpm, b.iZoneRpm)
                && close(a.deadTimeSec, b.deadTimeSec)
                && close(a.plantAccel, b.plantAccel)
                && close(a.coastTauSec, b.coastTauSec)
                && close(a.rpmFilterTauSec, b.rpmFilterTauSec)
                && close(a.readyToleranceRpm, b.readyToleranceRpm)
                && close(a.readySettleSec, b.readySettleSec)
                && close(a.maxRpm, b.maxRpm)
                && close(a.noiseStdRpm, b.noiseStdRpm)
                && close(a.expectedBallDropRpm, b.expectedBallDropRpm)
                && close(a.ballDropCalibRpm, b.ballDropCalibRpm)
                && close(a.ballDurationSec, b.ballDurationSec)
                && a.ballDetectionEnabled == b.ballDetectionEnabled
                && a.faultAutoRepairEnabled == b.faultAutoRepairEnabled
                && close(a.faultConfirmSec, b.faultConfirmSec);
    }

    private static void deleteRecursive(File f) {
        if (f == null || !f.exists()) return;
        File[] kids = f.listFiles();
        if (kids != null) {
            for (File k : kids) deleteRecursive(k);
        }
        if (!f.delete()) {
            // Best-effort temp cleanup
        }
    }

    private static RobotSpec makeZaganosSpec() {
        return new RobotSpec("R2_Zaganos", 4463.0, 0.79, 0.2628, 2.81e-4,
                1403.0, 105.0, 0.078, 0.024, 0.003, 0.016, 0.036, 0.038, 1.0, 28.0);
    }

    private static double mean(List<Double> v) {
        if (v.isEmpty()) return 0.0;
        double s = 0.0;
        for (double x : v) s += x;
        return s / v.size();
    }

    private static double std(List<Double> v) {
        if (v.size() < 2) return 0.0;
        double m = mean(v), s = 0.0;
        for (double x : v) s += (x - m) * (x - m);
        return Math.sqrt(s / (v.size() - 1));
    }

    private static double median(List<Double> v) {
        if (v.isEmpty()) return 0.0;
        double[] a = new double[v.size()];
        for (int i = 0; i < a.length; i++) a[i] = v.get(i);
        Arrays.sort(a);
        int mid = a.length / 2;
        return (a.length % 2 == 1) ? a[mid] : 0.5 * (a[mid - 1] + a[mid]);
    }

    // ==================== Main Runner ====================
    public static void main(String[] args) {
        long t0 = System.currentTimeMillis();

        List<RobotSpec> robots = Arrays.asList(
                new RobotSpec("R1_HeavySteel", 2200.0, 1.60, 0.18, 2.1e-4,
                        2600.0, 42.0, 0.065, 0.024, 0.003, 0.016, 0.036, 0.038, 1.0, 28.0),
                makeZaganosSpec(),
                new RobotSpec("R3_LightStealth", 7800.0, 0.35, 0.14, 1.8e-4,
                        2200.0, 270.0, 0.090, 0.024, 0.003, 0.016, 0.036, 0.038, 1.0, 28.0),
                new RobotSpec("R4_SlowLoop20Hz", 4000.0, 0.75, 0.22, 2.5e-4,
                        1500.0, 115.0, 0.080, 0.050, 0.006, 0.036, 0.068, 0.045, 1.0, 28.0),
                new RobotSpec("R5_FastLoop100Hz", 4800.0, 0.65, 0.20, 2.3e-4,
                        1800.0, 110.0, 0.078, 0.010, 0.0015, 0.007, 0.015, 0.065, 2.0, 28.0)
        );

        System.out.println("# FsaShooterCore Cross-Robot & ZAGANOS A/B Verification Desk");
        System.out.println();
        System.out.println("| Robot | Baseline Rec | HMM_DelayAligned Rec | Base Ov | HMM Ov | Calm PowStd | Det% | FP% | FalseFaults |");
        System.out.println("|---|---:|---:|---:|---:|---:|---:|---:|---:|");

        Metrics zagBase = null, zagHmm = null;
        for (int i = 0; i < robots.size(); i++) {
            RobotSpec r = robots.get(i);
            FsaShooterCore.Config baseCfg = synthesizeTunarConfig(r, false);
            FsaShooterCore.Config hmmCfg = synthesizeTunarConfig(r, true);
            r.ballAreaNom = calibrateBallArea(r, baseCfg);

            long seed = 20261221L + i * 10000L;
            Metrics mBase = evaluateRobot(r, baseCfg, seed);
            Metrics mHmm = evaluateRobot(r, hmmCfg, seed);
            if ("R2_Zaganos".equals(r.name)) {
                zagBase = mBase;
                zagHmm = mHmm;
            }

            System.out.printf(Locale.US,
                    "| %s | %.1f ms | %.1f ms | +%.1f RPM | +%.1f RPM | %.4f | %.1f%% | %.2f%% | %d |%n",
                    r.name, mBase.recAllMedMs, mHmm.recAllMedMs, mBase.overshootMeanRpm, mHmm.overshootMeanRpm,
                    mHmm.calmPowStd, mHmm.hmmDetPct, mHmm.calmFpPct, mHmm.falseFaultFrames);

            if ("R1_HeavySteel".equals(r.name)) {
                check(r.name, "recovery < 185 ms", mHmm.recAllMedMs < 185.0,
                        String.format(Locale.US, "%.1f ms", mHmm.recAllMedMs));
                check(r.name, "overshoot < 15 RPM", mHmm.overshootMeanRpm < 15.0,
                        String.format(Locale.US, "+%.1f RPM", mHmm.overshootMeanRpm));
                check(r.name, "calm PowStd < 0.06", mHmm.calmPowStd < 0.06,
                        String.format(Locale.US, "%.4f", mHmm.calmPowStd));
                check(r.name, "0 false faults", mHmm.falseFaultFrames == 0,
                        "falseFaultFrames=" + mHmm.falseFaultFrames);
            } else if ("R2_Zaganos".equals(r.name)) {
                check(r.name, "HMM beats Baseline & < 180 ms",
                        mHmm.recAllMedMs < mBase.recAllMedMs && mHmm.recAllMedMs < 180.0,
                        String.format(Locale.US, "HMM=%.1f ms vs Base=%.1f ms (delta=%.1f ms)",
                                mHmm.recAllMedMs, mBase.recAllMedMs, mBase.recAllMedMs - mHmm.recAllMedMs));
                check(r.name, "overshoot < 15 RPM",
                        mHmm.overshootMeanRpm < 15.0,
                        String.format(Locale.US, "HMM=+%.1f RPM (Base=+%.1f RPM)",
                                mHmm.overshootMeanRpm, mBase.overshootMeanRpm));
                check(r.name, "Det >= 95%", mHmm.hmmDetPct >= 95.0,
                        String.format(Locale.US, "%.1f%%", mHmm.hmmDetPct));
                check(r.name, "0 false faults", mHmm.falseFaultFrames == 0,
                        "falseFaultFrames=" + mHmm.falseFaultFrames);
            } else if ("R3_LightStealth".equals(r.name)) {
                check(r.name, "HMM beats Baseline recovery",
                        mHmm.recAllMedMs < mBase.recAllMedMs,
                        String.format(Locale.US, "HMM=%.1f ms vs Base=%.1f ms", mHmm.recAllMedMs, mBase.recAllMedMs));
                check(r.name, "overshoot < 45 RPM", mHmm.overshootMeanRpm < 45.0,
                        String.format(Locale.US, "+%.1f RPM", mHmm.overshootMeanRpm));
                check(r.name, "Det >= 95%", mHmm.hmmDetPct >= 95.0,
                        String.format(Locale.US, "%.1f%%", mHmm.hmmDetPct));
                check(r.name, "0 false faults", mHmm.falseFaultFrames == 0,
                        "falseFaultFrames=" + mHmm.falseFaultFrames);
            } else if ("R4_SlowLoop20Hz".equals(r.name)) {
                check(r.name, "calm PowStd < 0.06", mHmm.calmPowStd < 0.06,
                        String.format(Locale.US, "%.4f", mHmm.calmPowStd));
                check(r.name, "recovery < 215 ms", mHmm.recAllMedMs < 215.0,
                        String.format(Locale.US, "%.1f ms", mHmm.recAllMedMs));
                check(r.name, "overshoot < 25 RPM", mHmm.overshootMeanRpm < 25.0,
                        String.format(Locale.US, "+%.1f RPM", mHmm.overshootMeanRpm));
                check(r.name, "0 false faults", mHmm.falseFaultFrames == 0,
                        "falseFaultFrames=" + mHmm.falseFaultFrames);
            } else if ("R5_FastLoop100Hz".equals(r.name)) {
                check(r.name, "Det >= 85%", mHmm.hmmDetPct >= 85.0,
                        String.format(Locale.US, "%.1f%%", mHmm.hmmDetPct));
                check(r.name, "FP < 3%", mHmm.calmFpPct < 3.0,
                        String.format(Locale.US, "%.2f%%", mHmm.calmFpPct));
                check(r.name, "recovery < 210 ms", mHmm.recAllMedMs < 210.0,
                        String.format(Locale.US, "%.1f ms", mHmm.recAllMedMs));
                check(r.name, "overshoot < 15 RPM", mHmm.overshootMeanRpm < 15.0,
                        String.format(Locale.US, "+%.1f RPM", mHmm.overshootMeanRpm));
                check(r.name, "0 false faults", mHmm.falseFaultFrames == 0,
                        "falseFaultFrames=" + mHmm.falseFaultFrames);
            }
        }

        String r6Notes = runR6EdgeCases();
        System.out.printf(Locale.US, "| R6_HighRpm_EdgeCases | n/a | %s | n/a | n/a | n/a | n/a | n/a | 0 |%n", r6Notes);

        runCoarse28CprChecks();

        runJsonPersistenceChecks();

        check("Global", "zero_NaN_or_Infinity_across_all_scenarios",
                nanInfCount == 0, "nanInfCount=" + nanInfCount);

        if (zagBase != null && zagHmm != null) {
            System.out.println();
            System.out.printf(Locale.US,
                    "## ZAGANOS A/B Summary: Baseline FSA Rec=%.1f ms (B4=%.1f ms, Ov=+%.1f RPM) -> HMM DelayAligned Rec=%.1f ms (B4=%.1f ms, Ov=+%.1f RPM) | gain=%.1f ms%n",
                    zagBase.recAllMedMs, zagBase.recB4MedMs, zagBase.overshootMeanRpm,
                    zagHmm.recAllMedMs, zagHmm.recB4MedMs, zagHmm.overshootMeanRpm,
                    zagBase.recAllMedMs - zagHmm.recAllMedMs);
        }

        System.out.println();
        System.out.println("## Assertions");
        int passed = 0, failed = 0;
        for (AssertionRecord a : ASSERTIONS) {
            if (a.passed) passed++; else failed++;
            System.out.printf(Locale.US, "- [%s] **%s** -- %s (%s)%n",
                    a.passed ? "PASS" : "FAIL", a.scenario, a.check, a.detail);
        }
        double sec = (System.currentTimeMillis() - t0) / 1000.0;
        System.out.printf(Locale.US, "%nSummary: %d/%d assertions PASSED in %.2fs (nanInf=%d)%n",
                passed, passed + failed, sec, nanInfCount);
        if (failed > 0) {
            System.exit(1);
        }
    }
}
