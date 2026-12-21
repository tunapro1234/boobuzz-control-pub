package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import java.io.File;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * Self-contained Real-Java Cross-Robot & Edge-Case Verification Suite for FsaShooter.java.
 *
 * Drives the ACTUAL FsaShooter class (via minimal FTC SDK stubs, zero external jars)
 * against a 1 ms sub-stepped continuous flywheel physics plant across 6 distinct FTC robot
 * archetypes and critical edge cases (16-bit encoder wrap, low battery, OFF->ON spin-up,
 * sustained belt-slip fault confirmation + auto-clear, and JSON config round-trip).
 */
public class FsaShooterCrossRobotTest {
    private static final double NOM_V = 12.0;
    private static final double DT_SUB = 0.001;
    private static final double BURST_SPACING_S = 0.220;
    private static final int N_BURSTS = 20;
    private static final double CALM_SEC = 30.0;

    // ==================== Hardware Mocks ====================
    private static final class SimMotor implements DcMotorEx {
        private Direction direction = Direction.FORWARD;
        private RunMode mode = RunMode.RUN_WITHOUT_ENCODER;
        private ZeroPowerBehavior zeroPowerBehavior = ZeroPowerBehavior.FLOAT;
        private double power = 0.0;
        private double posTicks = 0.0;
        private double velTicksPerSec = 0.0;
        private boolean wrap16Bit = false;

        void setWrap16Bit(boolean wrap) { this.wrap16Bit = wrap; }

        void setKinematicState(double posTicks, double velTicksPerSec) {
            this.posTicks = posTicks;
            this.velTicksPerSec = velTicksPerSec;
        }

        @Override public void setDirection(Direction d) { this.direction = d; }
        @Override public Direction getDirection() { return direction; }
        @Override public void setPower(double p) { this.power = p; }
        @Override public double getPower() { return power; }
        @Override public void setMode(RunMode m) { this.mode = m; }
        @Override public RunMode getMode() { return mode; }
        @Override public void setZeroPowerBehavior(ZeroPowerBehavior z) { this.zeroPowerBehavior = z; }
        @Override public ZeroPowerBehavior getZeroPowerBehavior() { return zeroPowerBehavior; }

        @Override
        public int getCurrentPosition() {
            return (int) Math.round(posTicks);
        }

        @Override
        public double getVelocity() {
            if (wrap16Bit) {
                short wrapped = (short) Math.round(velTicksPerSec);
                return (double) wrapped;
            }
            return velTicksPerSec;
        }
    }

    private static final class SimVoltageSensor implements VoltageSensor {
        double voltage = 12.0;
        @Override public double getVoltage() { return voltage; }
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
            this.tOn = tOn; this.dur = dur; this.area = area; this.skew = skew;
        }
    }

    private static final class EpisodeResult {
        final double[] wTrueSub;
        final double[] powLoop;
        final double[] pBallLoop;
        final boolean[] faultConfirmedLoop;

        EpisodeResult(double[] wTrueSub, double[] powLoop, double[] pBallLoop, boolean[] faultConfirmedLoop) {
            this.wTrueSub = wTrueSub;
            this.powLoop = powLoop;
            this.pBallLoop = pBallLoop;
            this.faultConfirmedLoop = faultConfirmedLoop;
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
            double dt = Range.clip(r.dtMean + rng.nextGaussian() * r.dtStd, r.dtMin, r.dtMax);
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
                double frac = Range.clip((t - t0) / span, 0.0, 1.0);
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
                    double ph = Range.clip((i * DT_SUB - tCur) / dur, 0.0, 1.0);
                    v[i] -= depth * Math.pow(Math.sin(Math.PI * ph), 0.7);
                }
                tCur += 3.2 + rng.nextDouble() * 3.8;
            }
            for (int i = 0; i < nSub; i++) v[i] = Range.clip(v[i], 8.8, 12.8);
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
            double dur = Range.clip(r.ballDurSec * (0.88 + 0.24 * rng.nextDouble()), 0.045, 0.130);
            double area = r.ballAreaNom * (0.86 + 0.30 * rng.nextDouble());
            double skew = 0.78 + 0.37 * rng.nextDouble();
            list.add(new Pulse(tCur, dur, area, skew));
            tCur += BURST_SPACING_S + (-0.008 + 0.016 * rng.nextDouble());
        }
        return list;
    }

    // ==================== Exact ShooterTunarOpMode Gain Synthesis ====================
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

    private static FsaShooter.Config synthesizeTunarConfig(RobotSpec r, boolean ballDetEnabled) {
        double tauF = 0.028;
        double[] ns = estimateNoiseStd(r, tauF);
        double noiseRaw = ns[0];
        double noiseFilt = ns[1];

        // Exact ShooterTunarOpMode.java lines 406-421
        double dead = Range.clip(r.lPlant + 0.5 * r.dtMean, 0.025, 0.140);
        double dtLoop = Range.clip(r.dtMean, 0.004, 0.100);
        double noiseEff = Math.max(2.0, noiseFilt / 1.5);
        double lamFsa = Math.max(0.095, Math.max(2.2 * dtLoop, 1.35 * dead));
        double kpFsa = Math.min(1.0 / (r.b0 * lamFsa), 0.018 / noiseEff);
        double headroom = Math.max(0.20, 1.0 - (r.kS + r.kV * r.targetRpm));
        double kqDyn = Math.min(headroom / (25.0 * 25.0), 0.11 / Math.max(50.0, r.b0 * (dead + 0.5 * dtLoop)));
        double kqNoiseCap = 0.018 / Math.max(36.0, Math.pow(2.0 * noiseFilt, 2));
        double kqWs = Math.min(0.30 * kqDyn, kqNoiseCap);
        double kiFsa = Range.clip(0.0005 * (4463.0 / Math.max(200.0, r.b0)), 0.00025, 0.0012);

        FsaShooter.Config c = new FsaShooter.Config();
        c.kS = r.kS;
        c.kV = r.kV;
        c.kP = kpFsa;
        c.kI = kiFsa;
        c.kQ = kqWs;
        c.deadTimeSec = dead;
        c.plantAccel = r.b0;
        c.coastTauSec = r.tau;
        c.rpmFilterTauSec = tauF;
        c.noiseStdRpm = noiseRaw;
        c.iZoneRpm = 30.0;
        c.readyToleranceRpm = Math.max(20.0, Math.max(0.02 * r.targetRpm, 2.5 * noiseFilt));
        c.maxRpm = Math.max(2500.0, r.targetRpm * 2.0);
        c.expectedBallDropRpm = 0.0; // out-of-the-box physics auto-drop 0.024 * plantAccel
        c.ballDurationSec = 0.080;
        c.ballDetectionEnabled = ballDetEnabled;
        c.faultAutoRepairEnabled = false;
        c.faultConfirmSec = 1.0;
        return c;
    }

    // ==================== 1 ms Continuous Plant Running ACTUAL FsaShooter ====================
    private static EpisodeResult runEpisode(
            RobotSpec r, FsaShooter.Config cfg, double[] tsLoop, double[] noiseLoop,
            double[] vTrueSub, double[] dBallSub, boolean[] feedingLoop, long voltNoiseSeed) {
        int nSub = vTrueSub.length;
        int delaySteps = (int) Math.round(r.lPlant / DT_SUB);
        double v0 = vTrueSub[0];
        double uEq0 = r.kS + r.kV * r.targetRpm;
        double pInit = Range.clip(uEq0 * NOM_V / v0, 0.0, 1.0);

        double[] pBuf = new double[nSub + delaySteps + 10];
        Arrays.fill(pBuf, pInit);

        SimMotor m1 = new SimMotor();
        SimMotor m2 = new SimMotor();
        SimVoltageSensor vs = new SimVoltageSensor();
        vs.voltage = v0;

        FsaShooter shooter = new FsaShooter(m1, m2, r.ticksPerRev, vs).setConfig(cfg);
        shooter.setTargetRpm(r.targetRpm);

        // Pre-fill history naturally by stepping 0.30 s at nominal target speed before t=0
        double posTicks = 0.0;
        double w = r.targetRpm;
        int preSteps = Math.max(10, (int) Math.ceil(0.30 / r.dtMean));
        for (int k = 0; k < preSteps; k++) {
            posTicks += (w / 60.0) * r.ticksPerRev * r.dtMean;
            m1.setKinematicState(posTicks, (w / 60.0) * r.ticksPerRev);
            vs.voltage = v0;
            shooter.update(false, r.dtMean);
        }

        double pCmd = m1.getPower();
        Random vRng = new Random(voltNoiseSeed);

        int mLoops = tsLoop.length;
        double[] wAtSub = new double[nSub];
        double[] powLoop = new double[mLoops];
        double[] pBallLoop = new double[mLoops];
        boolean[] faultLoop = new boolean[mLoops];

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
            m1.setKinematicState(posTicks, (rawRpmMeas / 60.0) * r.ticksPerRev);
            vs.voltage = vTrueSub[curSub] + (voltNoiseSeed == 0L ? 0.0 : vRng.nextGaussian() * 0.06);

            shooter.update(feedingLoop[i], dt);
            pCmd = m1.getPower();

            powLoop[i] = shooter.power();
            pBallLoop[i] = shooter.ballProbability();
            faultLoop[i] = shooter.isFaultConfirmed();
        }
        return new EpisodeResult(wAtSub, powLoop, pBallLoop, faultLoop);
    }

    private static double calibrateBallArea(RobotSpec r, FsaShooter.Config baseCfg) {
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

    // ==================== Evaluate One Robot Under Actual FsaShooter ====================
    private static Metrics evaluateRobot(RobotSpec r, FsaShooter.Config cfg, long seedBase) {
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

    // ==================== R6: High-RPM Wrap & Edge Cases ====================
    private static String runR6EdgeCases() {
        StringBuilder notes = new StringBuilder();

        // --- 6a. 4500 RPM + 8192 CPR REV Through Bore 16-bit signed short wrap ---
        {
            double cpr = 8192.0;
            double target = 4500.0;
            double dt = 0.024;
            SimMotor m1 = new SimMotor();
            m1.setWrap16Bit(true);
            SimVoltageSensor vs = new SimVoltageSensor();
            vs.voltage = 12.0;
            FsaShooter.Config c = new FsaShooter.Config();
            c.maxRpm = 6000.0;
            c.rpmFilterTauSec = 0.028;
            FsaShooter shooter = new FsaShooter(m1, cpr, vs).setConfig(c);
            shooter.setTargetRpm(target);

            // Case 1: Spin up from 0 -> 4500 RPM, then hold steady 2.0 s
            double posTicks = 0.0;
            double maxErrSpinHold = 0.0;
            Random rng = new Random(6001L);
            for (int step = 0; step < 160; step++) {
                double t = step * dt;
                double wTrue = t < 1.5 ? (target * (t / 1.5)) : target;
                double measW = wTrue + (t >= 1.5 ? rng.nextGaussian() * 3.0 : 0.0);
                posTicks += (wTrue / 60.0) * cpr * dt;
                m1.setKinematicState(posTicks, (measW / 60.0) * cpr);
                shooter.update(false, dt);
                if (t >= 1.70) {
                    double err = Math.abs(shooter.rawRpm() - wTrue);
                    if (err > maxErrSpinHold) maxErrSpinHold = err;
                }
            }

            // Case 2: Cold-start FsaShooter while wheel is ALREADY at 4500 RPM (614,400 ticks/s -> wrapped short = +24,576!)
            SimMotor mCold = new SimMotor();
            mCold.setWrap16Bit(true);
            FsaShooter shooterCold = new FsaShooter(mCold, cpr, vs).setConfig(c);
            shooterCold.setTargetRpm(target);
            double posCold = 0.0;
            double maxErrColdHold = 0.0;
            for (int step = 0; step < 60; step++) {
                double t = step * dt;
                double measW = target + rng.nextGaussian() * 3.0;
                posCold += (target / 60.0) * cpr * dt;
                mCold.setKinematicState(posCold, (measW / 60.0) * cpr);
                shooterCold.update(false, dt);
                if (t >= 0.20) {
                    double err = Math.abs(shooterCold.rawRpm() - target);
                    if (err > maxErrColdHold) maxErrColdHold = err;
                }
            }
            double worstWrapErr = Math.max(maxErrSpinHold, maxErrColdHold);
            check("R6_EdgeCases", "8192CPR_4500RPM_16bit_wrap (spinup+coldstart)",
                    worstWrapErr <= 15.0,
                    String.format(Locale.US, "spinHoldMaxErr=%.2f RPM, coldStartMaxErr=%.2f RPM (limit <=15.0)",
                            maxErrSpinHold, maxErrColdHold));
            notes.append(String.format(Locale.US, "wrapErr=%.1fRPM", worstWrapErr));
        }

        // --- 6b. 11.0 V low battery steady tracking -> 0 false faults ---
        {
            RobotSpec z = makeZaganosSpec();
            FsaShooter.Config c = synthesizeTunarConfig(z, true);
            int nSub = (int) Math.round(10.0 / DT_SUB) + 1;
            Random rng = new Random(6002L);
            double[] tsL = sampleLoopSchedule(rng, 10.0, z);
            double[] nL = generateEncoderNoise(rng, tsL, z);
            double[] vSub = new double[nSub];
            Arrays.fill(vSub, 11.0);
            double[] db = new double[nSub];
            boolean[] fd = new boolean[tsL.length];
            Arrays.fill(fd, true);
            EpisodeResult ep = runEpisode(z, c, tsL, nL, vSub, db, fd, 60020L);
            int ff = 0;
            for (boolean f : ep.faultConfirmedLoop) if (f) ff++;
            check("R6_EdgeCases", "11.0V_low_battery_zero_false_faults",
                    ff == 0, "falseFaultFrames=" + ff + " over 10.0s @ 11.0V");
            notes.append(", lowBattFF=").append(ff);
        }

        // --- 6c. OFF -> ON toggle at identical targetRpm after coasting down -> 0 false shots & 0 false faults ---
        {
            RobotSpec z = makeZaganosSpec();
            FsaShooter.Config c = synthesizeTunarConfig(z, true);
            SimMotor m1 = new SimMotor();
            SimMotor m2 = new SimMotor();
            SimVoltageSensor vs = new SimVoltageSensor();
            vs.voltage = 11.6;
            FsaShooter shooter = new FsaShooter(m1, m2, z.ticksPerRev, vs).setConfig(c);

            int delaySteps = (int) Math.round(z.lPlant / DT_SUB);
            double[] pRing = new double[delaySteps + 1];
            int pIdx = 0;
            double w = 0.0, posTicks = 0.0;
            Random rng = new Random(6003L);

            // Phase 1: spin up to 1403 RPM (2.0 s)
            shooter.setTargetRpm(z.targetRpm);
            for (int k = 0; k < 85; k++) {
                for (int s = 0; s < 24; s++) {
                    double pDel = pRing[pIdx];
                    pRing[pIdx] = m1.getPower();
                    pIdx = (pIdx + 1) % pRing.length;
                    double dw = pDel <= 1e-4 ? (-w / z.tau) : z.b0 * (pDel * 11.6 / NOM_V - (z.kS + z.kV * w));
                    w = Math.max(0.0, w + dw * DT_SUB);
                    posTicks += (w / 60.0) * z.ticksPerRev * DT_SUB;
                }
                double raw = Math.max(0.0, w + rng.nextGaussian() * 13.23);
                m1.setKinematicState(posTicks, (raw / 60.0) * z.ticksPerRev);
                shooter.update(true, 0.024);
            }

            // Phase 2: OFF for 1.5 s (coast down)
            shooter.setTargetRpm(0.0);
            for (int k = 0; k < 63; k++) {
                for (int s = 0; s < 24; s++) {
                    double pDel = pRing[pIdx];
                    pRing[pIdx] = m1.getPower();
                    pIdx = (pIdx + 1) % pRing.length;
                    double dw = pDel <= 1e-4 ? (-w / z.tau) : z.b0 * (pDel * 11.6 / NOM_V - (z.kS + z.kV * w));
                    w = Math.max(0.0, w + dw * DT_SUB);
                    posTicks += (w / 60.0) * z.ticksPerRev * DT_SUB;
                }
                double raw = Math.max(0.0, w + rng.nextGaussian() * 13.23);
                m1.setKinematicState(posTicks, (raw / 60.0) * z.ticksPerRev);
                shooter.update(true, 0.024);
            }
            double coastedRpm = w;

            // Phase 3: Re-enable at IDENTICAL targetRpm (1403 RPM) with feeding=true -> must have 0 shots & 0 faults!
            shooter.resetShotCount();
            shooter.setTargetRpm(z.targetRpm);
            int falseFaultSpinup = 0;
            for (int k = 0; k < 105; k++) {
                for (int s = 0; s < 24; s++) {
                    double pDel = pRing[pIdx];
                    pRing[pIdx] = m1.getPower();
                    pIdx = (pIdx + 1) % pRing.length;
                    double dw = pDel <= 1e-4 ? (-w / z.tau) : z.b0 * (pDel * 11.6 / NOM_V - (z.kS + z.kV * w));
                    w = Math.max(0.0, w + dw * DT_SUB);
                    posTicks += (w / 60.0) * z.ticksPerRev * DT_SUB;
                }
                double raw = Math.max(0.0, w + rng.nextGaussian() * 13.23);
                m1.setKinematicState(posTicks, (raw / 60.0) * z.ticksPerRev);
                shooter.update(true, 0.024);
                if (shooter.isFaultConfirmed()) falseFaultSpinup++;
            }
            int shotsOnSpinup = shooter.getShotCount();
            check("R6_EdgeCases", "OFF_to_ON_identical_target_zero_false_shots_and_faults",
                    shotsOnSpinup == 0 && falseFaultSpinup == 0 && coastedRpm < 450.0,
                    String.format(Locale.US, "coastedRpm=%.0f, spinupShots=%d, spinupFalseFaults=%d",
                            coastedRpm, shotsOnSpinup, falseFaultSpinup));
            notes.append(", offOnShots=").append(shotsOnSpinup);
        }

        // --- 6d. Sustained belt slip / 45% torque loss -> confirms >=1.0s (not <0.8s), auto-clears >=2.0s ---
        {
            RobotSpec z = makeZaganosSpec();
            FsaShooter.Config c = synthesizeTunarConfig(z, true);
            SimMotor m1 = new SimMotor();
            SimMotor m2 = new SimMotor();
            SimVoltageSensor vs = new SimVoltageSensor();
            vs.voltage = 11.6;
            FsaShooter shooter = new FsaShooter(m1, m2, z.ticksPerRev, vs).setConfig(c);
            shooter.setTargetRpm(z.targetRpm);

            int delaySteps = (int) Math.round(z.lPlant / DT_SUB);
            double[] pRing = new double[delaySteps + 1];
            double pInit = Range.clip((z.kS + z.kV * z.targetRpm) * NOM_V / 11.6, 0.0, 1.0);
            Arrays.fill(pRing, pInit);
            int pIdx = 0;
            double w = z.targetRpm, posTicks = 0.0;
            Random rng = new Random(6004L);

            double t = 0.0;
            double dt = 0.024;
            double tFaultStart = 1.50;
            double tFaultEnd = 4.20;
            double tTotal = 8.50;

            boolean prematureFault = false;
            double tConfirmed = Double.NaN;
            double tFirstHealthyInBand = Double.NaN;
            double tCleared = Double.NaN;
            boolean prevConfirmed = false;

            while (t < tTotal) {
                boolean faultActive = (t >= tFaultStart && t < tFaultEnd);
                // 45% motor torque loss (e.g. belt slip / dead motor on 2-motor shooter):
                // motor delivers 0.55x of commanded drive torque against full load (kS + kV*w)
                double torqueScale = faultActive ? 0.55 : 1.0;

                for (int s = 0; s < 24; s++) {
                    double pDel = pRing[pIdx];
                    pRing[pIdx] = m1.getPower();
                    pIdx = (pIdx + 1) % pRing.length;
                    double dw;
                    if (pDel <= 1e-4) {
                        dw = -w / z.tau;
                    } else {
                        double u12 = pDel * 11.6 / NOM_V;
                        dw = z.b0 * (torqueScale * u12 - (z.kS + z.kV * w));
                    }
                    w = Math.max(0.0, w + dw * DT_SUB);
                    posTicks += (w / 60.0) * z.ticksPerRev * DT_SUB;
                }
                t += dt;
                double raw = Math.max(0.0, w + rng.nextGaussian() * 8.0);
                m1.setKinematicState(posTicks, (raw / 60.0) * z.ticksPerRev);
                shooter.update(true, dt);

                boolean conf = shooter.isFaultConfirmed();
                if (t < tFaultStart + 0.80 && conf) prematureFault = true;
                if (Double.isNaN(tConfirmed) && conf && t >= tFaultStart) tConfirmed = t - tFaultStart;
                if (t >= tFaultEnd) {
                    if (Double.isNaN(tFirstHealthyInBand) && Math.abs(z.targetRpm - shooter.rpm()) <= c.readyToleranceRpm) {
                        tFirstHealthyInBand = t;
                    }
                    if (prevConfirmed && !conf && Double.isNaN(tCleared)) {
                        tCleared = (t - (Double.isNaN(tFirstHealthyInBand) ? tFaultEnd : tFirstHealthyInBand)) + dt;
                    }
                }
                prevConfirmed = conf;
            }

            boolean confirmOk = !prematureFault && !Double.isNaN(tConfirmed) && tConfirmed >= 1.0 && tConfirmed <= 2.5;
            boolean clearOk = !Double.isNaN(tCleared) && tCleared >= 2.0 && tCleared <= 3.0 && !shooter.isFaultConfirmed();
            check("R6_EdgeCases", "45pct_torque_loss_confirm_and_autoclear",
                    confirmOk && clearOk,
                    String.format(Locale.US, "premature=%s, tConfirm=%.2fs (req >=1.0s), tClear=%.2fs (req >=2.0s), finalConf=%s",
                            prematureFault, tConfirmed, tCleared, shooter.isFaultConfirmed()));
            notes.append(String.format(Locale.US, ", faultConf=%.2fs/clr=%.2fs", tConfirmed, tCleared));
        }

        // --- 6e. JSON round-trip (toJson -> saveJson -> fromJson) ---
        {
            FsaShooter.Config orig = new FsaShooter.Config();
            orig.kS = 0.2415;
            orig.kV = 0.0002731;
            orig.kP = 0.002145;
            orig.kI = 0.000612;
            orig.kQ = 0.0000915;
            orig.iZoneRpm = 42.5;
            orig.deadTimeSec = 0.0625;
            orig.plantAccel = 5120.0;
            orig.coastTauSec = 0.93;
            orig.rpmFilterTauSec = 0.031;
            orig.readyToleranceRpm = 22.5;
            orig.readySettleSec = 0.055;
            orig.maxRpm = 5200.0;
            orig.noiseStdRpm = 18.7;
            orig.expectedBallDropRpm = 128.5;
            orig.ballDropCalibRpm = 1650.0;
            orig.ballDurationSec = 0.087;
            orig.ballDetectionEnabled = false;
            orig.faultAutoRepairEnabled = true;
            orig.faultConfirmSec = 1.25;

            File tmpFile = null;
            boolean saved = false;
            FsaShooter.Config loaded = null;
            try {
                tmpFile = File.createTempFile("fsa_cfg_rt_", ".json");
                saved = orig.saveJson(tmpFile.getAbsolutePath());
                loaded = FsaShooter.Config.fromJson(tmpFile);
            } catch (Exception e) {
                saved = false;
            } finally {
                if (tmpFile != null && tmpFile.exists()) {
                    if (!tmpFile.delete()) { /* best effort */ }
                }
            }
            boolean match = saved && loaded != null
                    && loaded.loadStatus().startsWith("loaded")
                    && eq(orig.kS, loaded.kS) && eq(orig.kV, loaded.kV)
                    && eq(orig.kP, loaded.kP) && eq(orig.kI, loaded.kI) && eq(orig.kQ, loaded.kQ)
                    && eq(orig.iZoneRpm, loaded.iZoneRpm) && eq(orig.deadTimeSec, loaded.deadTimeSec)
                    && eq(orig.plantAccel, loaded.plantAccel) && eq(orig.coastTauSec, loaded.coastTauSec)
                    && eq(orig.rpmFilterTauSec, loaded.rpmFilterTauSec)
                    && eq(orig.readyToleranceRpm, loaded.readyToleranceRpm)
                    && eq(orig.readySettleSec, loaded.readySettleSec)
                    && eq(orig.maxRpm, loaded.maxRpm) && eq(orig.noiseStdRpm, loaded.noiseStdRpm)
                    && eq(orig.expectedBallDropRpm, loaded.expectedBallDropRpm)
                    && eq(orig.ballDropCalibRpm, loaded.ballDropCalibRpm)
                    && eq(orig.ballDurationSec, loaded.ballDurationSec)
                    && orig.ballDetectionEnabled == loaded.ballDetectionEnabled
                    && orig.faultAutoRepairEnabled == loaded.faultAutoRepairEnabled
                    && eq(orig.faultConfirmSec, loaded.faultConfirmSec);
            check("R6_EdgeCases", "Config_JSON_round_trip_all_20_fields",
                    match, "saved=" + saved + ", status=" + (loaded != null ? loaded.loadStatus() : "null"));
            notes.append(", jsonRT=").append(match ? "OK" : "FAIL");
        }

        return notes.toString();
    }

    private static boolean eq(double a, double b) {
        return Math.abs(a - b) <= 1e-12 * Math.max(1.0, Math.abs(a));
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

        System.out.println("# Real-Java FsaShooter Cross-Robot Verification Suite");
        System.out.println();
        System.out.println("| Robot | Baseline Rec | HMM_DelayAligned Rec | Overshoot | Calm PowStd | Det% | FP% | FalseFaults |");
        System.out.println("|---|---:|---:|---:|---:|---:|---:|---:|");

        for (int i = 0; i < robots.size(); i++) {
            RobotSpec r = robots.get(i);
            FsaShooter.Config baseCfg = synthesizeTunarConfig(r, false);
            FsaShooter.Config hmmCfg = synthesizeTunarConfig(r, true);
            r.ballAreaNom = calibrateBallArea(r, baseCfg);

            long seed = 20261221L + i * 10000L;
            Metrics mBase = evaluateRobot(r, baseCfg, seed);
            Metrics mHmm = evaluateRobot(r, hmmCfg, seed);

            System.out.printf(Locale.US,
                    "| %s | %.1f ms | %.1f ms | +%.1f RPM | %.4f | %.1f%% | %.2f%% | %d |%n",
                    r.name, mBase.recAllMedMs, mHmm.recAllMedMs, mHmm.overshootMeanRpm,
                    mHmm.calmPowStd, mHmm.hmmDetPct, mHmm.calmFpPct, mHmm.falseFaultFrames);

            // Hard assertions per robot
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
                        String.format(Locale.US, "HMM=%.1f ms vs Base=%.1f ms", mHmm.recAllMedMs, mBase.recAllMedMs));
                check(r.name, "overshoot < 15 RPM", mHmm.overshootMeanRpm < 15.0,
                        String.format(Locale.US, "+%.1f RPM", mHmm.overshootMeanRpm));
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
        System.out.printf(Locale.US, "| R6_HighRpm_EdgeCases | n/a | %s | n/a | n/a | n/a | n/a | 0 |%n", r6Notes);

        System.out.println();
        System.out.println("## Assertions");
        int passed = 0, failed = 0;
        for (AssertionRecord a : ASSERTIONS) {
            if (a.passed) passed++; else failed++;
            System.out.printf(Locale.US, "- [%s] **%s** — %s (%s)%n",
                    a.passed ? "PASS" : "FAIL", a.scenario, a.check, a.detail);
        }
        double sec = (System.currentTimeMillis() - t0) / 1000.0;
        System.out.printf(Locale.US, "%nSummary: %d/%d assertions PASSED in %.2fs%n",
                passed, passed + failed, sec);
        if (failed > 0) {
            System.exit(1);
        }
    }
}
