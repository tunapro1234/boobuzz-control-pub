import org.firstinspires.ftc.teamcode.FsaTurretCore;
import org.firstinspires.ftc.teamcode.TurretFfModel;

import java.io.File;
import java.util.Locale;
import java.util.Random;

/**
 * Pure-JVM 1 kHz closed-loop verification desk for TurretFfModel & FsaTurretCore.
 *
 * <p>Tests:
 * <ol>
 *   <li>Parametric model competition (LINEAR vs RATIONAL + deadband-jump honesty, no POWER model)</li>
 *   <li>Closed-loop 1 kHz plant simulation across 3 actuators x 5 scenarios</li>
 *   <li>Soft-limit safety, cable-rip inward recovery, velocity-checked stall, CR-servo no-12/V scale,
 *       atomic JSON round-trip, NaN guard</li>
 * </ol>
 */
public final class FsaTurretDeskTest {

    private static final double PLANT_DT = 0.001; // 1 kHz physical plant integration
    private static final int CTRL_SUBSTEPS = 10;  // 100 Hz FTC control loop (10 ms)
    private static final double TICKS_PER_DEG = 8192.0 * 230.0 / 42.0 / 360.0;

    private static int passed = 0;
    private static int failed = 0;
    private static int nanOrInfCount = 0;

    // ==================== 1 kHz True Physical Plant ====================

    private interface SteadySpeedFn {
        double omegaEq(double uEff12V);
    }

    private static final class Plant1kHz {
        final SteadySpeedFn speedFn;
        final double tauSec;
        final double deadTimeSec;
        final double[] delayFifo;
        int fifoIdx = 0;

        double angleDeg = 0.0;
        double omegaDegS = 0.0;
        double vBatNominal = 12.4;
        double vBatSagPerU = 0.6;
        boolean regulatedRail = false;   // true for CR servos on regulated 5-6 V BEC rail
        double cableDragU12 = 0.0;       // constant directional torque disturbance (u12V)
        double torqueScale = 1.0;        // actuator power effectiveness (0.50 = 1 of 2 CR servos dead)
        double gyroKsPerKrpm = 0.0;      // Coulomb bearing friction per kRPM
        double gyroKvPerKrpm = 0.0;      // viscous bearing friction per kRPM
        double shooterRpm = 0.0;
        boolean jammed = false;

        Plant1kHz(SteadySpeedFn speedFn, double tauSec, double deadTimeSec) {
            this.speedFn = speedFn;
            this.tauSec = tauSec;
            this.deadTimeSec = deadTimeSec;
            int nDelay = Math.max(1, (int) Math.round(deadTimeSec / PLANT_DT));
            this.delayFifo = new double[nDelay];
        }

        void reset(double initAngleDeg) {
            angleDeg = initAngleDeg;
            omegaDegS = 0.0;
            for (int i = 0; i < delayFifo.length; i++) delayFifo[i] = 0.0;
            fifoIdx = 0;
        }

        double batteryVoltage(double uMotor) {
            return vBatNominal - vBatSagPerU * Math.abs(uMotor);
        }

        void step1kHz(double uMotor) {
            double vBat = batteryVoltage(uMotor);
            double u12V = regulatedRail ? uMotor : (uMotor * (vBat / 12.0));
            double uDelayed = delayFifo[fifoIdx];
            delayFifo[fifoIdx] = u12V;
            fifoIdx = (fifoIdx + 1) % delayFifo.length;

            if (jammed) {
                omegaDegS = 0.0;
                return;
            }

            // Apply actuator torque scaling (e.g. 0.50 = 1 dead CR servo) + cable drag + gyroscopic friction
            double uNet = uDelayed * torqueScale - cableDragU12;
            if (shooterRpm > 1.0) {
                double krpm = shooterRpm / 1000.0;
                double dGyroStatic = gyroKsPerKrpm * krpm;
                double dGyroVisc = gyroKvPerKrpm * krpm * Math.abs(omegaDegS);
                double dir = Math.abs(omegaDegS) > 1.0 ? Math.signum(omegaDegS) : Math.signum(uNet);
                if (Math.abs(uNet) <= dGyroStatic && Math.abs(omegaDegS) < 1.0) {
                    uNet = 0.0;
                } else {
                    uNet -= dir * (dGyroStatic + dGyroVisc);
                }
            }

            double omegaEq = speedFn.omegaEq(uNet);
            double decay = Math.exp(-PLANT_DT / tauSec);
            double omegaNext = omegaEq + (omegaDegS - omegaEq) * decay;
            angleDeg += 0.5 * (omegaDegS + omegaNext) * PLANT_DT;
            omegaDegS = omegaNext;
        }

        double quantizedAngleDeg() {
            return Math.round(angleDeg * TICKS_PER_DEG) / TICKS_PER_DEG;
        }
    }

    private static final class SimMetrics {
        double peakOvershootDeg;
        double settleSec;
        double steadyErrDeg;
        double steadyRmsDeg;
        double peakTrackErrDeg;
        double peakAbsPower;
        double steadyAbsPower;
        int steadyReversals;
        double peakAbsDHat;
        boolean faultAlertFired;
    }

    private static SimMetrics runStepSim(FsaTurretCore core,
                                         Plant1kHz plant,
                                         double startDeg,
                                         double targetDeg,
                                         double durationSec,
                                         double settleTolDeg,
                                         double steadyWindowStartSec) {
        core.reset();
        plant.reset(startDeg);
        double moveSign = Math.signum(targetDeg - startDeg);
        int totalTicks = (int) Math.round(durationSec / PLANT_DT);
        double ctrlDt = CTRL_SUBSTEPS * PLANT_DT;

        double prevMeasAngle = plant.quantizedAngleDeg();
        double uMotor = 0.0;
        double peakOver = 0.0;
        double settleSec = durationSec;
        double settledSince = Double.NaN;
        double peakAbsU = 0.0;
        double steadyErrSumSq = 0.0;
        double steadyErrSum = 0.0;
        double steadyPowerSum = 0.0;
        int steadySamples = 0;
        int reversals = 0;
        int lastNonZeroSign = 0;
        double peakDHat = 0.0;
        boolean faultFired = false;

        for (int k = 0; k < totalTicks; k++) {
            double t = k * PLANT_DT;
            if (k % CTRL_SUBSTEPS == 0) {
                double measAngle = plant.quantizedAngleDeg();
                double measOmega = (k == 0) ? 0.0 : (measAngle - prevMeasAngle) / ctrlDt;
                prevMeasAngle = measAngle;
                double vBat = plant.batteryVoltage(uMotor);
                uMotor = core.update(ctrlDt, measAngle, measOmega, targetDeg, 0.0, vBat, plant.shooterRpm);
                if (!Double.isFinite(uMotor)) {
                    nanOrInfCount++;
                    uMotor = 0.0;
                }
                if (core.isFaultAlertActive()) faultFired = true;
                if (Math.abs(uMotor) > peakAbsU) peakAbsU = Math.abs(uMotor);
                if (Math.abs(core.dHat()) > peakDHat) peakDHat = Math.abs(core.dHat());
                if (core.isFaultAlertActive()) faultFired = true;

                if (t >= steadyWindowStartSec) {
                    steadyPowerSum += Math.abs(uMotor);
                    int sgn = Math.abs(uMotor) > 0.03 ? (uMotor > 0 ? 1 : -1) : 0;
                    if (sgn != 0) {
                        if (lastNonZeroSign != 0 && sgn != lastNonZeroSign) {
                            reversals++;
                        }
                        lastNonZeroSign = sgn;
                    }
                }
            }
            plant.step1kHz(uMotor);

            if (Math.abs(moveSign) > 0.5) {
                double over = (plant.angleDeg - targetDeg) * moveSign;
                if (over > peakOver) peakOver = over;
            }
            double err = targetDeg - plant.angleDeg;
            if (Math.abs(err) <= settleTolDeg && Math.abs(plant.omegaDegS) <= 20.0) {
                if (Double.isNaN(settledSince)) settledSince = t;
                if (settleSec >= durationSec - 1e-6 && (t - settledSince) >= 0.08) {
                    settleSec = settledSince;
                }
            } else {
                settledSince = Double.NaN;
            }

            if (t >= steadyWindowStartSec) {
                steadyErrSum += Math.abs(err);
                steadyErrSumSq += err * err;
                steadySamples++;
            }
        }

        SimMetrics m = new SimMetrics();
        m.peakOvershootDeg = peakOver;
        m.settleSec = settleSec;
        m.steadyErrDeg = steadySamples > 0 ? (steadyErrSum / steadySamples) : Math.abs(targetDeg - plant.angleDeg);
        m.steadyRmsDeg = steadySamples > 0 ? Math.sqrt(steadyErrSumSq / steadySamples) : 0.0;
        m.peakAbsPower = peakAbsU;
        int steadyCtrlSamples = Math.max(1, steadySamples / CTRL_SUBSTEPS);
        m.steadyAbsPower = steadyPowerSum / steadyCtrlSamples;
        m.steadyReversals = reversals;
        m.peakAbsDHat = peakDHat;
        m.faultAlertFired = faultFired;
        return m;
    }

    private static SimMetrics runSpinTrackSim(FsaTurretCore core,
                                              Plant1kHz plant,
                                              double chassisOmegaDegS,
                                              boolean useOmegaFf,
                                              double durationSec) {
        core.reset();
        plant.reset(0.0);
        int totalTicks = (int) Math.round(durationSec / PLANT_DT);
        double ctrlDt = CTRL_SUBSTEPS * PLANT_DT;

        double prevMeasAngle = plant.quantizedAngleDeg();
        double uMotor = 0.0;
        double peakTrackErr = 0.0;
        double chassisAngle = 0.0;
        boolean faultFired = false;

        // Smoothly ramp chassis spin up over 0.25 s, hold constant for 0.65 s, track fixed field heading 0
        for (int k = 0; k < totalTicks; k++) {
            double t = k * PLANT_DT;
            double ramp = Math.min(1.0, t / 0.25);
            double wChassis = chassisOmegaDegS * ramp;
            chassisAngle += wChassis * PLANT_DT;
            double targetTurretDeg = -chassisAngle; // hold world angle 0
            double omegaFf = useOmegaFf ? (-wChassis) : 0.0;

            if (k % CTRL_SUBSTEPS == 0) {
                double measAngle = plant.quantizedAngleDeg();
                double measOmega = (k == 0) ? 0.0 : (measAngle - prevMeasAngle) / ctrlDt;
                prevMeasAngle = measAngle;
                double vBat = plant.batteryVoltage(uMotor);
                uMotor = core.update(ctrlDt, measAngle, measOmega, targetTurretDeg, omegaFf, vBat, plant.shooterRpm);
                if (!Double.isFinite(uMotor)) {
                    nanOrInfCount++;
                    uMotor = 0.0;
                }
                if (core.isFaultAlertActive()) faultFired = true;
            }
            plant.step1kHz(uMotor);

            // Evaluate steady tracking error once spin has reached full speed and ramp transient decayed
            if (t >= 0.45 && t <= durationSec - 0.05) {
                double err = Math.abs(targetTurretDeg - plant.angleDeg);
                if (err > peakTrackErr) peakTrackErr = err;
            }
        }
        SimMetrics m = new SimMetrics();
        m.peakTrackErrDeg = peakTrackErr;
        m.faultAlertFired = faultFired;
        return m;
    }

    // ==================== Suite 1: Model Competition ====================

    private static TurretFfModel[] runModelCompetitionTests() {
        System.out.println("=== SUITE 1: Parametric Model Competition (TurretFfModel.fitDirection) ===");
        Random rng = new Random(25577L);

        // 1A: DC Motor (linear: u = 0.045 + 0.00235 * w) with fine breakout ramp (steady-state averaged noise ~0.4 deg/s)
        double[] dcU = {0.01, 0.02, 0.03, 0.04, 0.05, 0.056, 0.062, 0.08, 0.12, 0.20, 0.32, 0.48, 0.65, 0.82, 0.96};
        double[] dcW = new double[dcU.length];
        for (int i = 0; i < dcU.length; i++) {
            double trueW = dcU[i] <= 0.045 ? 0.0 : (dcU[i] - 0.045) / 0.00235;
            dcW[i] = Math.max(0.0, trueW + (trueW > 0 ? rng.nextGaussian() * 0.4 : 0.0));
        }
        TurretFfModel.DirModel dcFit = TurretFfModel.fitDirection(dcU, dcW);
        System.out.printf(Locale.US,
                "  [1A DC Motor]  winner=%s R2=%.5f rmseU=%.5f kS=%.4f kV=%.6f uBreak=%.3f wMin=%.2f wMax=%.1f%n",
                dcFit.modelType, dcFit.r2, dcFit.rmseU, dcFit.kS, dcFit.kV,
                dcFit.uBreakout, dcFit.omegaMinMoveDegS, dcFit.omegaMaxDegS);
        check("1A DC picks LINEAR", dcFit.modelType == TurretFfModel.ModelType.LINEAR,
                "got " + dcFit.modelType);
        check("1A DC R^2 > 0.995", dcFit.r2 > 0.995, String.format(Locale.US, "R2=%.5f", dcFit.r2));
        check("1A DC omegaMinMove < 5 deg/s", dcFit.omegaMinMoveDegS < 5.0,
                String.format(Locale.US, "wMin=%.2f", dcFit.omegaMinMoveDegS));

        // 1B: Non-Linear Saturating CR Servo (Axon MAX MK2: u = 0.040 + 0.045 * w / (290 - w))
        double[] axU = {0.01, 0.02, 0.03, 0.0408, 0.045, 0.06, 0.09, 0.14, 0.22, 0.34, 0.50, 0.70, 0.92};
        double[] axW = new double[axU.length];
        for (int i = 0; i < axU.length; i++) {
            double du = axU[i] - 0.040;
            double trueW = du <= 0.0 ? 0.0 : (290.0 * du) / (0.045 + du);
            axW[i] = Math.max(0.0, trueW + (trueW > 0 ? rng.nextGaussian() * 0.6 : 0.0));
        }
        TurretFfModel.DirModel axFit = TurretFfModel.fitDirection(axU, axW);
        double axLinRmse = linearOnlyRmse(axU, axW, axFit.omegaMinMoveDegS);
        double axRatio = axLinRmse / Math.max(1e-9, axFit.rmseU);
        System.out.printf(Locale.US,
                "  [1B Axon CR]   winner=%s R2=%.5f rmseU=%.5f (linRmse=%.5f, %.1fx better) kS=%.4f a=%.4f asym=%.1f wMin=%.2f wMax=%.1f%n",
                axFit.modelType, axFit.r2, axFit.rmseU, axLinRmse, axRatio,
                axFit.kS, axFit.a, axFit.omegaAsym, axFit.omegaMinMoveDegS, axFit.omegaMaxDegS);
        check("1B Axon picks RATIONAL",
                axFit.modelType == TurretFfModel.ModelType.RATIONAL,
                "got " + axFit.modelType);
        check("1B Axon beats LINEAR RMSE by > 3x", axRatio > 3.0,
                String.format(Locale.US, "ratio=%.2fx", axRatio));
        check("1D TurretFfModel has only LINEAR and RATIONAL (no POWER bloat)",
                TurretFfModel.ModelType.values().length == 2,
                "count=" + TurretFfModel.ModelType.values().length);

        // 1C: Deadband-Jump SWYFT CR Servo (0 for u < 0.06, jumps to 58 deg/s at u = 0.06)
        double[] swU = {0.01, 0.02, 0.03, 0.04, 0.05, 0.06, 0.08, 0.11, 0.16, 0.24, 0.36, 0.52, 0.72, 0.92};
        double[] swW = new double[swU.length];
        for (int i = 0; i < swU.length; i++) {
            swW[i] = swyftTrueSteadySpeed(swU[i]);
        }
        TurretFfModel.DirModel swFit = TurretFfModel.fitDirection(swU, swW);
        double swPredBelow1 = swFit.steadySpeedForPowerMag(0.03, 0.0, 0.0);
        double swPredBelow2 = swFit.steadySpeedForPowerMag(0.055, 0.0, 0.0);
        double swPredAtBreak = swFit.steadySpeedForPowerMag(0.06, 0.0, 0.0);
        System.out.printf(Locale.US,
                "  [1C SWYFT CR]  winner=%s R2=%.5f uBreak=%.3f wMin=%.1f w(0.03)=%.1f w(0.055)=%.1f w(0.06)=%.1f%n",
                swFit.modelType, swFit.r2, swFit.uBreakout, swFit.omegaMinMoveDegS,
                swPredBelow1, swPredBelow2, swPredAtBreak);
        check("1C SWYFT measures omegaMinMove ~58 deg/s",
                Math.abs(swFit.omegaMinMoveDegS - 58.0) < 2.0,
                String.format(Locale.US, "wMin=%.2f", swFit.omegaMinMoveDegS));
        check("1C SWYFT does NOT hallucinate 10 deg/s creep below breakout",
                swPredBelow1 == 0.0 && swPredBelow2 == 0.0 && swPredAtBreak >= 55.0,
                String.format(Locale.US, "w(0.03)=%.1f w(0.055)=%.1f w(0.06)=%.1f",
                        swPredBelow1, swPredBelow2, swPredAtBreak));

        TurretFfModel dcModel = makeSymmetricModel(dcFit);
        TurretFfModel axModel = makeSymmetricModel(axFit);
        TurretFfModel swModel = makeSymmetricModel(swFit);
        return new TurretFfModel[]{dcModel, axModel, swModel};
    }

    private static double swyftTrueSteadySpeed(double uMag) {
        if (uMag < 0.06 - 1e-9) return 0.0;
        // Jumps straight to 58 deg/s at u = 0.06 and saturates smoothly toward 212 deg/s
        double du = uMag - 0.06;
        return 58.0 + (154.0 * du) / (0.048 + du);
    }

    private static TurretFfModel makeSymmetricModel(TurretFfModel.DirModel dir) {
        TurretFfModel m = new TurretFfModel();
        TurretFfModel.copyDir(dir, m.pos);
        TurretFfModel.copyDir(dir, m.neg);
        return m;
    }

    private static double linearOnlyRmse(double[] u, double[] w, double minW) {
        int n = 0;
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (int i = 0; i < u.length; i++) {
            if (w[i] >= minW - 1e-6 && w[i] > TurretFfModel.MOVE_DETECT_DEG_S) {
                n++; sx += w[i]; sy += u[i]; sxx += w[i] * w[i]; sxy += w[i] * u[i];
            }
        }
        double kv = (n * sxy - sx * sy) / Math.max(1e-12, n * sxx - sx * sx);
        double ks = (sy - kv * sx) / n;
        double sse = 0.0;
        for (int i = 0; i < u.length; i++) {
            if (w[i] >= minW - 1e-6 && w[i] > TurretFfModel.MOVE_DETECT_DEG_S) {
                double e = u[i] - (ks + kv * w[i]);
                sse += e * e;
            }
        }
        return Math.sqrt(sse / Math.max(1, n));
    }

    // ==================== Suite 2: Closed-Loop 1 kHz (3 Actuators x 5 Scenarios) ====================

    private static void runClosedLoopTests(TurretFfModel dcModel,
                                           TurretFfModel axModel,
                                           TurretFfModel swModel) {
        System.out.println("\n=== SUITE 2: Closed-Loop 1 kHz Control (3 Actuators x 5 Scenarios) ===");

        // ---------- Actuator 1: DC Motor 12V ----------
        System.out.println("  --- Actuator 1: DC Motor 12V (tau=45ms, L=40ms) ---");
        Plant1kHz dcPlant = new Plant1kHz(u -> {
            double mag = Math.abs(u);
            if (mag <= 0.045) return 0.0;
            return Math.copySign((mag - 0.045) / 0.00235, u);
        }, 0.045, 0.040);

        FsaTurretCore.Config dcCfg = FsaTurretCore.synthesizeConfig(
                FsaTurretCore.ActuatorType.DC_MOTOR, dcModel, 0.045, 0.040, 0.60);
        FsaTurretCore dcCore = new FsaTurretCore(dcCfg);

        // Scenario 1: 90 deg step
        SimMetrics dc90 = runStepSim(dcCore, dcPlant, 0.0, 90.0, 1.20, 1.0, 0.80);
        System.out.printf(Locale.US,
                "    S1 90 deg step:  settle=%.3fs over=%.2f deg steady=%.3f deg peakU=%.2f%n",
                dc90.settleSec, dc90.peakOvershootDeg, dc90.steadyErrDeg, dc90.peakAbsPower);
        check("DC 90 deg overshoot < 1.0 deg", dc90.peakOvershootDeg < 1.0,
                String.format(Locale.US, "over=%.2f", dc90.peakOvershootDeg));
        check("DC 90 deg full-throttle launch (peakU > 0.95)", dc90.peakAbsPower > 0.95,
                String.format(Locale.US, "peakU=%.2f", dc90.peakAbsPower));
        check("DC 90 deg fast settle (< 0.55s)", dc90.settleSec < 0.55,
                String.format(Locale.US, "settle=%.3fs", dc90.settleSec));

        // Scenario 2: 180 deg step (-90 -> +90)
        SimMetrics dc180 = runStepSim(dcCore, dcPlant, -90.0, 90.0, 1.50, 1.0, 1.05);
        System.out.printf(Locale.US,
                "    S2 180 deg step: settle=%.3fs over=%.2f deg steady=%.3f deg peakU=%.2f%n",
                dc180.settleSec, dc180.peakOvershootDeg, dc180.steadyErrDeg, dc180.peakAbsPower);
        check("DC 180 deg overshoot < 1.0 deg", dc180.peakOvershootDeg < 1.0,
                String.format(Locale.US, "over=%.2f", dc180.peakOvershootDeg));
        check("DC 180 deg settle < 0.85s", dc180.settleSec < 0.85,
                String.format(Locale.US, "settle=%.3fs", dc180.settleSec));

        // Scenario 3: 5 deg fine step
        SimMetrics dc5 = runStepSim(dcCore, dcPlant, 0.0, 5.0, 1.00, 0.5, 0.55);
        System.out.printf(Locale.US,
                "    S3 5 deg fine:   settle=%.3fs over=%.3f deg rms=%.4f deg%n",
                dc5.settleSec, dc5.peakOvershootDeg, dc5.steadyRmsDeg);
        check("DC 5 deg fine RMS < 0.10 deg", dc5.steadyRmsDeg < 0.10,
                String.format(Locale.US, "rms=%.4f", dc5.steadyRmsDeg));

        // Scenario 4: 180 deg/s chassis spin (with vs without omega_ff)
        SimMetrics dcSpinFf = runSpinTrackSim(dcCore, dcPlant, 180.0, true, 0.90);
        SimMetrics dcSpinNoFf = runSpinTrackSim(dcCore, dcPlant, 180.0, false, 0.90);
        System.out.printf(Locale.US,
                "    S4 180 deg/s spin: with omega_ff peakErr=%.3f deg | without=%.2f deg%n",
                dcSpinFf.peakTrackErrDeg, dcSpinNoFf.peakTrackErrDeg);
        check("DC 180 deg/s spin w/ omega_ff < 1.0 deg", dcSpinFf.peakTrackErrDeg < 1.0,
                String.format(Locale.US, "peak=%.3f", dcSpinFf.peakTrackErrDeg));
        check("DC 180 deg/s spin w/o omega_ff > 15 deg (proves omega_ff value)",
                dcSpinNoFf.peakTrackErrDeg > 15.0,
                String.format(Locale.US, "peak=%.2f", dcSpinNoFf.peakTrackErrDeg));

        // Scenario 5: Cable drag +0.14 + Shooter gyro friction (1500 RPM) -> DOB ON vs DOB OFF
        dcPlant.cableDragU12 = 0.14;
        dcPlant.shooterRpm = 1500.0;
        dcPlant.gyroKsPerKrpm = 0.025;
        dcPlant.gyroKvPerKrpm = 0.00015;
        // Model knows part of gyro coupling (from TurretGyroTunar); cable drag +0.14 is unmodeled
        dcCfg.ffModel.kSGyroPerKrpm = 0.020;
        dcCfg.ffModel.kVGyroPerKrpm = 0.00012;

        dcCfg.dobEnabled = true;
        dcCore.setConfig(dcCfg);
        SimMetrics dcDobOn = runStepSim(dcCore, dcPlant, 0.0, 90.0, 1.50, 1.0, 1.00);

        dcCfg.dobEnabled = false;
        dcCore.setConfig(dcCfg);
        SimMetrics dcDobOff = runStepSim(dcCore, dcPlant, 0.0, 90.0, 1.50, 1.0, 1.00);
        System.out.printf(Locale.US,
                "    S5 Drag+Gyro:    DOB ON steady=%.3f deg over=%.2f deg | DOB OFF steady=%.2f deg%n",
                dcDobOn.steadyErrDeg, dcDobOn.peakOvershootDeg, dcDobOff.steadyErrDeg);
        check("DC Drag+Gyro DOB ON steady < 0.50 deg", dcDobOn.steadyErrDeg < 0.50,
                String.format(Locale.US, "steady=%.3f", dcDobOn.steadyErrDeg));
        check("DC Drag+Gyro DOB ON overshoot < 1.0 deg", dcDobOn.peakOvershootDeg < 1.0,
                String.format(Locale.US, "over=%.2f", dcDobOn.peakOvershootDeg));
        check("DC Drag+Gyro DOB OFF lags > 3.0 deg", dcDobOff.steadyErrDeg > 3.0,
                String.format(Locale.US, "steady=%.2f", dcDobOff.steadyErrDeg));

        // ---------- Actuator 2: Non-Linear Axon MAX MK2 CR ----------
        System.out.println("  --- Actuator 2: Non-Linear Axon MAX MK2 CR (tau=35ms, L=55ms) ---");
        Plant1kHz axPlant = new Plant1kHz(u -> {
            double mag = Math.abs(u);
            double du = mag - 0.040;
            if (du <= 0.0) return 0.0;
            return Math.copySign((290.0 * du) / (0.045 + du), u);
        }, 0.035, 0.055);
        axPlant.regulatedRail = true;

        FsaTurretCore.Config axCfg = FsaTurretCore.synthesizeConfig(
                FsaTurretCore.ActuatorType.CR_SERVO, axModel, 0.035, 0.055, 0.60);
        FsaTurretCore axCore = new FsaTurretCore(axCfg);

        SimMetrics ax90 = runStepSim(axCore, axPlant, 0.0, 90.0, 1.40, 1.0, 0.95);
        SimMetrics ax180 = runStepSim(axCore, axPlant, -90.0, 90.0, 1.80, 1.0, 1.30);
        SimMetrics ax5 = runStepSim(axCore, axPlant, 0.0, 5.0, 1.00, 0.5, 0.60);
        SimMetrics axSpin = runSpinTrackSim(axCore, axPlant, 120.0, true, 0.90);

        axPlant.cableDragU12 = 0.12;
        axPlant.shooterRpm = 1500.0;
        axPlant.gyroKsPerKrpm = 0.020;
        axCfg.ffModel.kSGyroPerKrpm = 0.018;
        axCfg.dobEnabled = true;
        axCore.setConfig(axCfg);
        SimMetrics axDobOn = runStepSim(axCore, axPlant, 0.0, 90.0, 1.60, 1.0, 1.10);
        axCfg.dobEnabled = false;
        axCore.setConfig(axCfg);
        SimMetrics axDobOff = runStepSim(axCore, axPlant, 0.0, 90.0, 1.60, 1.0, 1.10);

        System.out.printf(Locale.US,
                "    S1 90 deg:  settle=%.3fs over=%.2f deg | S2 180 deg: over=%.2f | S3 5 deg rms=%.3f%n",
                ax90.settleSec, ax90.peakOvershootDeg, ax180.peakOvershootDeg, ax5.steadyRmsDeg);
        System.out.printf(Locale.US,
                "    S4 120 deg/s spin: peakErr=%.2f deg | S5 Drag DOB ON=%.3f deg vs OFF=%.2f deg%n",
                axSpin.peakTrackErrDeg, axDobOn.steadyErrDeg, axDobOff.steadyErrDeg);
        check("Axon 90 deg overshoot < 1.0 deg", ax90.peakOvershootDeg < 1.0,
                String.format(Locale.US, "over=%.2f", ax90.peakOvershootDeg));
        check("Axon 180 deg overshoot < 1.0 deg", ax180.peakOvershootDeg < 1.0,
                String.format(Locale.US, "over=%.2f", ax180.peakOvershootDeg));
        check("Axon 5 deg fine RMS < 0.20 deg", ax5.steadyRmsDeg < 0.20,
                String.format(Locale.US, "rms=%.4f", ax5.steadyRmsDeg));
        check("Axon 120 deg/s spin w/ omega_ff < 1.5 deg", axSpin.peakTrackErrDeg < 1.5,
                String.format(Locale.US, "peak=%.2f", axSpin.peakTrackErrDeg));
        check("Axon Drag DOB ON steady < 0.50 deg (beats DOB OFF)",
                axDobOn.steadyErrDeg < 0.50 && axDobOff.steadyErrDeg > 2.0,
                String.format(Locale.US, "ON=%.3f OFF=%.2f", axDobOn.steadyErrDeg, axDobOff.steadyErrDeg));

        // ---------- Actuator 3: Deadband-Jump SWYFT CR ----------
        System.out.println("  --- Actuator 3: Deadband-Jump SWYFT CR (wMin=58 deg/s, tau=35ms, L=55ms) ---");
        Plant1kHz swPlant = new Plant1kHz(u -> {
            double mag = Math.abs(u);
            return Math.copySign(swyftTrueSteadySpeed(mag), u);
        }, 0.035, 0.055);
        swPlant.regulatedRail = true;

        FsaTurretCore.Config swCfg = FsaTurretCore.synthesizeConfig(
                FsaTurretCore.ActuatorType.CR_SERVO, swModel, 0.035, 0.055, 0.60);
        FsaTurretCore swCore = new FsaTurretCore(swCfg);

        SimMetrics sw90 = runStepSim(swCore, swPlant, 0.0, 90.0, 1.80, swCfg.stopBandDeg * 1.2, 1.20);
        SimMetrics sw180 = runStepSim(swCore, swPlant, -90.0, 90.0, 2.20, swCfg.stopBandDeg * 1.2, 1.60);
        SimMetrics sw10 = runStepSim(swCore, swPlant, 0.0, 10.0, 1.40, swCfg.stopBandDeg * 1.2, 0.85);
        SimMetrics swSpin = runSpinTrackSim(swCore, swPlant, 120.0, true, 0.90);

        swPlant.cableDragU12 = 0.06;
        SimMetrics swDrag = runStepSim(swCore, swPlant, 0.0, 90.0, 2.00, swCfg.stopBandDeg * 1.3, 1.35);

        System.out.printf(Locale.US,
                "    S1 90 deg:  steady=%.2f deg over=%.2f deg steadyU=%.3f reversals=%d%n",
                sw90.steadyErrDeg, sw90.peakOvershootDeg, sw90.steadyAbsPower, sw90.steadyReversals);
        System.out.printf(Locale.US,
                "    S2 180 deg: steady=%.2f deg reversals=%d | S3 10 deg: steady=%.2f deg steadyU=%.3f rev=%d%n",
                sw180.steadyErrDeg, sw180.steadyReversals, sw10.steadyErrDeg, sw10.steadyAbsPower, sw10.steadyReversals);
        System.out.printf(Locale.US,
                "    S4 120 deg/s spin: peakErr=%.2f deg | S5 Drag +0.06: steady=%.2f deg rev=%d%n",
                swSpin.peakTrackErrDeg, swDrag.steadyErrDeg, swDrag.steadyReversals);
        check("SWYFT 90 deg zero limit-cycle chatter (0 reversals & 0 steady power)",
                sw90.steadyReversals == 0 && sw90.steadyAbsPower < 1e-6 && sw90.steadyErrDeg <= swCfg.stopBandDeg * 1.4,
                String.format(Locale.US, "rev=%d steadyU=%.3f err=%.2f",
                        sw90.steadyReversals, sw90.steadyAbsPower, sw90.steadyErrDeg));
        check("SWYFT 180 deg zero limit-cycle chatter",
                sw180.steadyReversals == 0 && sw180.steadyAbsPower < 1e-6 && sw180.steadyErrDeg <= swCfg.stopBandDeg * 1.4,
                String.format(Locale.US, "rev=%d steadyU=%.3f err=%.2f",
                        sw180.steadyReversals, sw180.steadyAbsPower, sw180.steadyErrDeg));
        check("SWYFT 10 deg fine zero chatter & holds inside stopBand",
                sw10.steadyReversals == 0 && sw10.steadyAbsPower < 1e-6 && sw10.steadyErrDeg <= swCfg.stopBandDeg * 1.4,
                String.format(Locale.US, "rev=%d steadyU=%.3f err=%.2f",
                        sw10.steadyReversals, sw10.steadyAbsPower, sw10.steadyErrDeg));
        check("SWYFT 120 deg/s spin tracks smoothly (< 2.5 deg)",
                swSpin.peakTrackErrDeg < 2.5,
                String.format(Locale.US, "peak=%.2f", swSpin.peakTrackErrDeg));
        check("SWYFT Drag settles with zero chatter",
                swDrag.steadyReversals == 0 && swDrag.steadyErrDeg <= swCfg.stopBandDeg * 1.5,
                String.format(Locale.US, "rev=%d err=%.2f", swDrag.steadyReversals, swDrag.steadyErrDeg));

        boolean anyHealthyFault = dc90.faultAlertFired || dc180.faultAlertFired || dc5.faultAlertFired
                || dcSpinFf.faultAlertFired || dcDobOn.faultAlertFired
                || ax90.faultAlertFired || ax180.faultAlertFired || ax5.faultAlertFired
                || axSpin.faultAlertFired || axDobOn.faultAlertFired
                || sw90.faultAlertFired || sw180.faultAlertFired || sw10.faultAlertFired
                || swSpin.faultAlertFired || swDrag.faultAlertFired;
        check("Suite 2: 1.0 s DOB fault alert stays FALSE on all healthy runs",
                !anyHealthyFault,
                "anyHealthyFault=" + anyHealthyFault);
    }

    // ==================== Suite 3: Safety, Stall & JSON Round-Trip ====================

    private static void runSafetyAndJsonTests(TurretFfModel dcModel, TurretFfModel axModel, TurretFfModel swModel) {
        System.out.println("\n=== SUITE 3: Safety, Stall Alarm, CR-Servo Guard, JSON Round-Trip & NaN Guard ===");
        FsaTurretCore.Config cfg = FsaTurretCore.synthesizeConfig(
                FsaTurretCore.ActuatorType.DC_MOTOR, dcModel, 0.045, 0.040, 0.60);
        cfg.ffModel.pos.modelType = TurretFfModel.ModelType.LINEAR;
        cfg.ffModel.neg.modelType = TurretFfModel.ModelType.RATIONAL;
        cfg.ffModel.neg.a = 0.038;
        cfg.ffModel.neg.omegaAsym = 285.0;
        cfg.ffModel.kSGyroPerKrpm = 0.0234;
        cfg.ffModel.kVGyroPerKrpm = 0.000187;
        cfg.minAngleDeg = -180.0;
        cfg.maxAngleDeg = 180.0;

        // 3A: Soft-limit clamp & cable-rip guard (blocks outward push, permits inward return-to-safe-zone recovery)
        FsaTurretCore core = new FsaTurretCore(cfg);
        core.update(0.010, 175.0, 0.0, 240.0, 0.0, 12.0, 0.0);
        check("3A Soft-limit clamps +240 deg -> +180 deg",
                Math.abs(core.lastClampedTarget() - 180.0) < 1e-9,
                "clamped=" + core.lastClampedTarget());
        core.update(0.010, -175.0, 0.0, -250.0, 0.0, 12.0, 0.0);
        check("3A Soft-limit clamps -250 deg -> -180 deg",
                Math.abs(core.lastClampedTarget() + 180.0) < 1e-9,
                "clamped=" + core.lastClampedTarget());

        core.reset();
        double emHiRecovery = core.update(0.010, 186.0, 0.0, 180.0, 0.0, 12.0, 0.0);
        boolean hiTripped = core.isEmergencyLimitTripped();
        core.reset();
        double emHiOutward = core.update(0.010, 186.0, -200.0, 240.0, 50.0, 12.0, 0.0);
        core.reset();
        double emLoRecovery = core.update(0.010, -186.0, 0.0, -180.0, 0.0, 12.0, 0.0);
        boolean loTripped = core.isEmergencyLimitTripped();
        core.reset();
        double emLoOutward = core.update(0.010, -186.0, 200.0, -240.0, -50.0, 12.0, 0.0);
        check("3A Cable-rip guard past +-185 deg blocks outward push & allows inward recovery",
                hiTripped && emHiRecovery < 0.0 && emHiOutward <= 0.0
                        && loTripped && emLoRecovery > 0.0 && emLoOutward >= 0.0,
                String.format(Locale.US, "hiRec=%.3f hiOut=%.3f loRec=%.3f loOut=%.3f",
                        emHiRecovery, emHiOutward, emLoRecovery, emLoOutward));

        // 3B: Stall detection (jammed turret -> |dHat| >= 0.95*dMax AND |measOmega| < 8 deg/s for > 0.5 s)
        FsaTurretCore.Config stallCfg = FsaTurretCore.synthesizeConfig(
                FsaTurretCore.ActuatorType.DC_MOTOR, dcModel, 0.045, 0.040, 0.60);
        FsaTurretCore stallCore = new FsaTurretCore(stallCfg);
        Plant1kHz jammedPlant = new Plant1kHz(u -> {
            double mag = Math.abs(u);
            return mag <= 0.045 ? 0.0 : Math.copySign((mag - 0.045) / 0.00235, u);
        }, 0.045, 0.040);
        jammedPlant.jammed = true;
        boolean earlyAlarm = false;
        boolean trippedBy09s = false;
        double uMotor = 0.0;
        for (int k = 0; k < 1000; k++) {
            double t = k * PLANT_DT;
            if (k % CTRL_SUBSTEPS == 0) {
                uMotor = stallCore.update(0.010, jammedPlant.angleDeg, jammedPlant.omegaDegS, 90.0, 0.0, 12.0, 0.0);
                if (!Double.isFinite(uMotor)) nanOrInfCount++;
                if (t < 0.45 && stallCore.isStalled()) earlyAlarm = true;
                if (t >= 0.90 && stallCore.isStalled()) trippedBy09s = true;
            }
            jammedPlant.step1kHz(uMotor);
        }
        System.out.printf(Locale.US,
                "  [3B Stall Guard] dHat=%.3f (dMax=%.3f) stallTimer=%.2fs stalled=%s%n",
                stallCore.dHat(), stallCfg.dMax, stallCore.stallTimerSec(), stallCore.isStalled());
        check("3B Stall alarm triggers after >0.5s when jammed (|w| < 8 deg/s)",
                !earlyAlarm && trippedBy09s && Math.abs(stallCore.dHat()) >= 0.95 * stallCfg.dMax,
                "early=" + earlyAlarm + " tripped=" + trippedBy09s + " dHat=" + stallCore.dHat());

        // 3B2: Velocity-checked stall guard must NOT false-trip when turret is still moving (>= 8 deg/s)
        FsaTurretCore movingCore = new FsaTurretCore(stallCfg);
        for (int i = 0; i < 120; i++) {
            // Large speed error pushes dHat to +dMax, but turret is still moving at +20 deg/s (>= 8 deg/s)
            movingCore.update(0.010, 0.0 + i * 0.2, 20.0, 120.0, 0.0, 12.0, 0.0);
        }
        check("3B2 Velocity-checked stall does NOT trip while moving at 20 deg/s",
                !movingCore.isStalled() && movingCore.stallTimerSec() == 0.0
                        && Math.abs(movingCore.dHat()) >= 0.95 * stallCfg.dMax,
                String.format(Locale.US, "dHat=%.3f timer=%.2f stalled=%s",
                        movingCore.dHat(), movingCore.stallTimerSec(), movingCore.isStalled()));

        // 3E: CR_SERVO must NOT apply 12/V battery scaling and must output strictly 0.0 in deadband hold
        FsaTurretCore.Config crCfg = FsaTurretCore.synthesizeConfig(
                FsaTurretCore.ActuatorType.CR_SERVO, swModel, 0.035, 0.055, 0.60);
        FsaTurretCore crLowV = new FsaTurretCore(crCfg);
        FsaTurretCore crHiV = new FsaTurretCore(crCfg);
        double uCrLowV = crLowV.update(0.010, 0.0, 0.0, 60.0, 0.0, 9.0, 0.0);
        double uCrHiV = crHiV.update(0.010, 0.0, 0.0, 60.0, 0.0, 13.5, 0.0);
        FsaTurretCore dcLowV = new FsaTurretCore(cfg);
        FsaTurretCore dcHiV = new FsaTurretCore(cfg);
        double uDcLowV = dcLowV.update(0.010, 0.0, 0.0, 5.0, 0.0, 9.0, 0.0);
        double uDcHiV = dcHiV.update(0.010, 0.0, 0.0, 5.0, 0.0, 13.5, 0.0);
        check("3E CR_SERVO skips 12/V battery scaling (DC_MOTOR scales 12/V)",
                Math.abs(uCrLowV - uCrHiV) < 1e-12 && uDcLowV > uDcHiV * 1.15,
                String.format(Locale.US, "CR(9V=%.4f,13.5V=%.4f) DC(9V=%.4f,13.5V=%.4f)",
                        uCrLowV, uCrHiV, uDcLowV, uDcHiV));

        // 3E2: CR_SERVO deadband hold outputs strictly 0.0 even when DOB has nonzero dHat
        FsaTurretCore crHold = new FsaTurretCore(crCfg);
        Plant1kHz dragSwPlant = new Plant1kHz(u -> Math.copySign(swyftTrueSteadySpeed(Math.abs(u)), u), 0.035, 0.055);
        dragSwPlant.regulatedRail = true;
        dragSwPlant.cableDragU12 = 0.08;
        double uHoldLast = 1.0;
        double dHatInHold = 0.0;
        boolean enteredHold = false;
        double prevHoldAng = 0.0;
        double uDrive = 0.0;
        for (int k = 0; k < 1500; k++) {
            if (k % CTRL_SUBSTEPS == 0) {
                double ang = dragSwPlant.quantizedAngleDeg();
                double w = (k == 0) ? 0.0 : (ang - prevHoldAng) / (CTRL_SUBSTEPS * PLANT_DT);
                prevHoldAng = ang;
                uDrive = crHold.update(CTRL_SUBSTEPS * PLANT_DT, ang, w, 60.0, 0.0, 10.5, 0.0);
                if (crHold.isInDeadbandHold()) {
                    enteredHold = true;
                    dHatInHold = crHold.dHat();
                    uHoldLast = uDrive;
                }
            }
            dragSwPlant.step1kHz(uDrive);
        }
        check("3E2 CR_SERVO deadband hold outputs strictly 0.0 (zero buzzing)",
                enteredHold && Math.abs(dHatInHold) > 0.02 && uHoldLast == 0.0,
                String.format(Locale.US, "inHold=%s dHat=%.3f uHold=%.4f",
                        enteredHold, dHatInHold, uHoldLast));

        // 3C: JSON round-trip (toJson -> fromJson + atomic file save/load + legacy POWER fallback)
        String json = cfg.toJson();
        FsaTurretCore.Config rt = FsaTurretCore.Config.fromJson(json);
        boolean exactMatch = rt.actuatorType == cfg.actuatorType
                && rt.ffModel.pos.modelType == cfg.ffModel.pos.modelType
                && rt.ffModel.neg.modelType == cfg.ffModel.neg.modelType
                && close(rt.ffModel.neg.a, cfg.ffModel.neg.a)
                && close(rt.ffModel.neg.omegaAsym, cfg.ffModel.neg.omegaAsym)
                && close(rt.ffModel.pos.uBreakout, cfg.ffModel.pos.uBreakout)
                && close(rt.ffModel.pos.omegaMinMoveDegS, cfg.ffModel.pos.omegaMinMoveDegS)
                && close(rt.ffModel.kSGyroPerKrpm, cfg.ffModel.kSGyroPerKrpm)
                && close(rt.ffModel.kVGyroPerKrpm, cfg.ffModel.kVGyroPerKrpm)
                && close(rt.tauSec, cfg.tauSec)
                && close(rt.deadTimeSec, cfg.deadTimeSec)
                && close(rt.kPPos, cfg.kPPos)
                && close(rt.aBrakeDegS2, cfg.aBrakeDegS2)
                && close(rt.kPVel, cfg.kPVel)
                && close(rt.tauDobSec, cfg.tauDobSec)
                && close(rt.dMax, cfg.dMax)
                && close(rt.minAngleDeg, cfg.minAngleDeg)
                && close(rt.maxAngleDeg, cfg.maxAngleDeg);
        check("3C JSON toJson -> fromJson exact round-trip", exactMatch, "mismatch in parsed config");

        String legacyPowerJson = json.replace("\"LINEAR\"", "\"POWER\"");
        FsaTurretCore.Config legacyParsed = FsaTurretCore.Config.fromJson(legacyPowerJson);
        check("3C Legacy POWER modelType in JSON safely falls back to LINEAR",
                legacyParsed.ffModel.pos.modelType == TurretFfModel.ModelType.LINEAR,
                "got " + legacyParsed.ffModel.pos.modelType);

        File tmpFile = new File("/tmp/turret_tunar_roundtrip_test.json");
        boolean saved = cfg.saveToFile(tmpFile.getPath());
        FsaTurretCore.Config loaded = FsaTurretCore.Config.loadFromFile(tmpFile.getPath());
        //noinspection ResultOfMethodCallIgnored
        tmpFile.delete();
        check("3C Atomic saveToFile -> loadFromFile",
                saved && loaded.loadStatus.startsWith("loaded")
                        && close(loaded.aBrakeDegS2, cfg.aBrakeDegS2)
                        && close(loaded.ffModel.kSGyroPerKrpm, cfg.ffModel.kSGyroPerKrpm),
                "saved=" + saved + " status=" + loaded.loadStatus);

        // 3F: Total Recovery simplePidfMode (0 deg hold + 90 deg return-to-zero, zero CR-servo buzz, clean switch back)
        {
            // 3F1: SWYFT CR servo — 0 deg hold & 90 deg return-to-zero
            FsaTurretCore.Config recSwCfg = FsaTurretCore.synthesizeConfig(
                    FsaTurretCore.ActuatorType.CR_SERVO, swModel, 0.035, 0.055, 0.60);
            FsaTurretCore recSwCore = new FsaTurretCore(recSwCfg);
            recSwCore.setSimplePidfMode(true);
            Plant1kHz recSwPlant = new Plant1kHz(u -> Math.copySign(swyftTrueSteadySpeed(Math.abs(u)), u), 0.035, 0.055);
            recSwPlant.regulatedRail = true;

            SimMetrics swHold0 = runStepSim(recSwCore, recSwPlant, 0.0, 0.0, 1.00, recSwCfg.stopBandDeg, 0.20);
            SimMetrics swRet90 = runStepSim(recSwCore, recSwPlant, 90.0, 0.0, 2.20, recSwCfg.stopBandDeg * 1.4, 1.50);
            System.out.printf(Locale.US,
                    "  [3F SWYFT Rec] 0deg hold steadyU=%.4f err=%.2f | 90->0 steady=%.2f deg over=%.2f deg steadyU=%.4f rev=%d%n",
                    swHold0.steadyAbsPower, swHold0.steadyErrDeg,
                    swRet90.steadyErrDeg, swRet90.peakOvershootDeg, swRet90.steadyAbsPower, swRet90.steadyReversals);
            check("3F1 SWYFT simplePidfMode 0 deg hold has strictly 0.0 power (zero buzz)",
                    recSwCore.isSimplePidfMode() && swHold0.peakAbsPower == 0.0 && swHold0.steadyErrDeg < 1e-6,
                    String.format(Locale.US, "peakU=%.4f err=%.3f", swHold0.peakAbsPower, swHold0.steadyErrDeg));
            check("3F1 SWYFT simplePidfMode 90->0 settles inside stopBand with zero buzz & zero chatter",
                    swRet90.steadyErrDeg <= recSwCfg.stopBandDeg * 1.2 && swRet90.steadyAbsPower < 1e-6 && swRet90.steadyReversals == 0,
                    String.format(Locale.US, "steady=%.2f stopBand=%.2f steadyU=%.4f rev=%d over=%.2f",
                            swRet90.steadyErrDeg, recSwCfg.stopBandDeg, swRet90.steadyAbsPower, swRet90.steadyReversals, swRet90.peakOvershootDeg));

            // 3F2: DC motor — 90 deg return-to-zero + battery 12/V scaling vs CR_SERVO + clean switch back to normal Cascade FSA
            FsaTurretCore.Config recDcCfg = FsaTurretCore.synthesizeConfig(
                    FsaTurretCore.ActuatorType.DC_MOTOR, dcModel, 0.045, 0.040, 0.60);
            FsaTurretCore recDcCore = new FsaTurretCore(recDcCfg);
            recDcCore.setSimplePidfMode(true);
            Plant1kHz recDcPlant = new Plant1kHz(u -> {
                double mag = Math.abs(u);
                return mag <= 0.045 ? 0.0 : Math.copySign((mag - 0.045) / 0.00235, u);
            }, 0.045, 0.040);

            SimMetrics dcRet90 = runStepSim(recDcCore, recDcPlant, 90.0, 0.0, 2.00, 1.0, 1.30);
            FsaTurretCore recCrLow = new FsaTurretCore(recSwCfg);
            recCrLow.setSimplePidfMode(true);
            FsaTurretCore recCrHi = new FsaTurretCore(recSwCfg);
            recCrHi.setSimplePidfMode(true);
            double uRecCrLow = recCrLow.update(0.010, 20.0, 0.0, 0.0, 0.0, 9.0, 0.0);
            double uRecCrHi = recCrHi.update(0.010, 20.0, 0.0, 0.0, 0.0, 13.5, 0.0);
            FsaTurretCore recDcLow = new FsaTurretCore(recDcCfg);
            recDcLow.setSimplePidfMode(true);
            FsaTurretCore recDcHi = new FsaTurretCore(recDcCfg);
            recDcHi.setSimplePidfMode(true);
            double uRecDcLow = recDcLow.update(0.010, 20.0, 0.0, 0.0, 0.0, 9.0, 0.0);
            double uRecDcHi = recDcHi.update(0.010, 20.0, 0.0, 0.0, 0.0, 13.5, 0.0);

            // Switch back cleanly to normal Cascade FSA mode
            recDcCore.setSimplePidfMode(false);
            SimMetrics dcBackToFsa = runStepSim(recDcCore, recDcPlant, 0.0, 90.0, 1.20, 1.0, 0.80);
            System.out.printf(Locale.US,
                    "  [3F DC Rec]    90->0 steady=%.3f deg over=%.2f deg | Back->FSA 90deg over=%.2f deg settle=%.3fs%n",
                    dcRet90.steadyErrDeg, dcRet90.peakOvershootDeg, dcBackToFsa.peakOvershootDeg, dcBackToFsa.settleSec);
            check("3F2 DC simplePidfMode 90->0 settles cleanly (< 1.0 deg steady)",
                    dcRet90.steadyErrDeg < 1.0,
                    String.format(Locale.US, "steady=%.3f over=%.2f", dcRet90.steadyErrDeg, dcRet90.peakOvershootDeg));
            check("3F2 simplePidfMode DC scales 12/V while CR_SERVO skips 12/V",
                    Math.abs(uRecCrLow - uRecCrHi) < 1e-12 && Math.abs(uRecDcLow) > Math.abs(uRecDcHi) * 1.15,
                    String.format(Locale.US, "CR(9V=%.4f,13.5V=%.4f) DC(9V=%.4f,13.5V=%.4f)",
                            uRecCrLow, uRecCrHi, uRecDcLow, uRecDcHi));
            check("3F3 Clean switch back from simplePidfMode to normal Cascade FSA",
                    !recDcCore.isSimplePidfMode() && dcBackToFsa.peakOvershootDeg < 1.0 && dcBackToFsa.settleSec < 0.55,
                    String.format(Locale.US, "over=%.2f settle=%.3fs", dcBackToFsa.peakOvershootDeg, dcBackToFsa.settleSec));
        }

        // 3G: Head-to-head Sabotaged-FF, 1-of-2 CR-servo-dead, and 1.0 s DOB Fault Alert verification
        {
            FsaTurretCore.Config healthySwCfg = FsaTurretCore.synthesizeConfig(
                    FsaTurretCore.ActuatorType.CR_SERVO, swModel, 0.035, 0.055, 0.60);
            FsaTurretCore.Config sabCfg = healthySwCfg.copy();
            sabCfg.ffModel.pos.kS *= 0.55;
            sabCfg.ffModel.pos.kV *= 0.60;
            sabCfg.ffModel.pos.a *= 0.60;
            sabCfg.ffModel.pos.uBreakout *= 0.55;
            sabCfg.ffModel.neg.kS *= 0.55;
            sabCfg.ffModel.neg.kV *= 0.60;
            sabCfg.ffModel.neg.a *= 0.60;
            sabCfg.ffModel.neg.uBreakout *= 0.55;

            Plant1kHz swPlantSab = new Plant1kHz(u -> Math.copySign(swyftTrueSteadySpeed(Math.abs(u)), u), 0.035, 0.055);
            swPlantSab.regulatedRail = true;

            // 3G1a: Sabotaged-FF head-to-head on Axon saturating CR (0 -> +45 deg, 2.2 s)
            FsaTurretCore.Config healthyAxCfg = FsaTurretCore.synthesizeConfig(
                    FsaTurretCore.ActuatorType.CR_SERVO, axModel, 0.035, 0.055, 0.60);
            FsaTurretCore.Config sabAxCfg = healthyAxCfg.copy();
            sabAxCfg.ffModel.pos.kS *= 0.55;
            sabAxCfg.ffModel.pos.kV *= 0.60;
            sabAxCfg.ffModel.pos.a *= 0.60;
            sabAxCfg.ffModel.pos.uBreakout *= 0.55;
            sabAxCfg.ffModel.neg.kS *= 0.55;
            sabAxCfg.ffModel.neg.kV *= 0.60;
            sabAxCfg.ffModel.neg.a *= 0.60;
            sabAxCfg.ffModel.neg.uBreakout *= 0.55;

            Plant1kHz axPlantSab = new Plant1kHz(u -> {
                double mag = Math.abs(u);
                double du = mag - 0.040;
                return du <= 0.0 ? 0.0 : Math.copySign((290.0 * du) / (0.045 + du), u);
            }, 0.035, 0.055);
            axPlantSab.regulatedRail = true;

            FsaTurretCore dobAxCore = new FsaTurretCore(sabAxCfg.copy());
            dobAxCore.setSimplePidfMode(false);
            SimMetrics dobAxSab = runStepSim(dobAxCore, axPlantSab, 0.0, 45.0, 2.20, 1.5, 1.80);

            FsaTurretCore pidfAxCore = new FsaTurretCore(sabAxCfg.copy());
            pidfAxCore.setSimplePidfMode(true);
            SimMetrics pidfAxSab = runStepSim(pidfAxCore, axPlantSab, 0.0, 45.0, 2.20, 1.5, 1.80);

            System.out.printf(Locale.US,
                    "  [3G1a SabFF Axon 0->45] DOB: err=%.2fd set=%.2fs ov=%.2fd dHat=%.3f flt=%s | PIDF: err=%.2fd set=%.2fs ov=%.2fd%n",
                    dobAxSab.steadyErrDeg, dobAxSab.settleSec, dobAxSab.peakOvershootDeg, dobAxSab.peakAbsDHat,
                    dobAxSab.faultAlertFired ? "Y" : "N",
                    pidfAxSab.steadyErrDeg, pidfAxSab.settleSec, pidfAxSab.peakOvershootDeg);
            check("3G1a Sabotaged-FF (Axon CR, 2.2s): Cascade+DOB cuts overshoot vs Simple Pos PIDF and stays bounded",
                    dobAxSab.peakOvershootDeg < pidfAxSab.peakOvershootDeg
                            && dobAxSab.steadyErrDeg < 4.0 && pidfAxSab.steadyErrDeg < 4.0,
                    String.format(Locale.US, "DOB(err=%.2f set=%.2f ov=%.2f) PIDF(err=%.2f set=%.2f ov=%.2f)",
                            dobAxSab.steadyErrDeg, dobAxSab.settleSec, dobAxSab.peakOvershootDeg,
                            pidfAxSab.steadyErrDeg, pidfAxSab.settleSec, pidfAxSab.peakOvershootDeg));

            // 3G1b: Sabotaged-FF head-to-head on SWYFT deadband-jump CR (0 -> +45 deg, 2.2 s)
            double swSettleTol = Math.max(2.0, Math.max(sabCfg.onTargetTolDeg, sabCfg.stopBandDeg * 1.45));
            FsaTurretCore dobSabCore = new FsaTurretCore(sabCfg.copy());
            dobSabCore.setSimplePidfMode(false);
            SimMetrics dobSab = runStepSim(dobSabCore, swPlantSab, 0.0, 45.0, 2.20, swSettleTol, 1.80);

            FsaTurretCore pidfSabCore = new FsaTurretCore(sabCfg.copy());
            pidfSabCore.setSimplePidfMode(true);
            SimMetrics pidfSab = runStepSim(pidfSabCore, swPlantSab, 0.0, 45.0, 2.20, swSettleTol, 1.80);

            System.out.printf(Locale.US,
                    "  [3G1b SabFF SWYFT 0->45] DOB: err=%.2fd set=%.2fs ov=%.2fd dHat=%.3f flt=%s | PIDF: err=%.2fd set=%.2fs ov=%.2fd%n",
                    dobSab.steadyErrDeg, dobSab.settleSec, dobSab.peakOvershootDeg, dobSab.peakAbsDHat,
                    dobSab.faultAlertFired ? "Y" : "N",
                    pidfSab.steadyErrDeg, pidfSab.settleSec, pidfSab.peakOvershootDeg);
            check("3G1b Sabotaged-FF (SWYFT CR): Cascade+DOB and Simple Pos PIDF both converge inside hold band",
                    dobSab.steadyErrDeg <= swSettleTol && pidfSab.steadyErrDeg <= swSettleTol
                            && pidfSab.settleSec < 1.80,
                    String.format(Locale.US, "DOB(err=%.2f set=%.2f ov=%.2f) PIDF(err=%.2f set=%.2f ov=%.2f) tol=%.2f",
                            dobSab.steadyErrDeg, dobSab.settleSec, dobSab.peakOvershootDeg,
                            pidfSab.steadyErrDeg, pidfSab.settleSec, pidfSab.peakOvershootDeg, swSettleTol));

            // 3G2: 1-of-2 CR-servo-dead (50% torqueScale + 0.03 drag) head-to-head (0 -> +45 deg, 2.2 s)
            Plant1kHz oneServoDeadPlant = new Plant1kHz(u -> Math.copySign(swyftTrueSteadySpeed(Math.abs(u)), u), 0.035, 0.055);
            oneServoDeadPlant.regulatedRail = true;
            oneServoDeadPlant.torqueScale = 0.50;
            oneServoDeadPlant.cableDragU12 = 0.03;

            FsaTurretCore dobDeadCore = new FsaTurretCore(healthySwCfg.copy());
            dobDeadCore.setSimplePidfMode(false);
            SimMetrics dobDead = runStepSim(dobDeadCore, oneServoDeadPlant, 0.0, 45.0, 2.20, swSettleTol, 1.80);

            FsaTurretCore pidfDeadCore = new FsaTurretCore(healthySwCfg.copy());
            pidfDeadCore.setSimplePidfMode(true);
            SimMetrics pidfDead = runStepSim(pidfDeadCore, oneServoDeadPlant, 0.0, 45.0, 2.20, swSettleTol, 1.80);

            System.out.printf(Locale.US,
                    "  [3G2 1-of-2 Dead 0->45] DOB: err=%.2fd set=%.2fs ov=%.2fd dHat=%.3f flt=%s | PIDF: err=%.2fd set=%.2fs ov=%.2fd%n",
                    dobDead.steadyErrDeg, dobDead.settleSec, dobDead.peakOvershootDeg, dobDead.peakAbsDHat,
                    dobDead.faultAlertFired ? "Y" : "N",
                    pidfDead.steadyErrDeg, pidfDead.settleSec, pidfDead.peakOvershootDeg);
            check("3G2 1-of-2 CR-servo-dead: Cascade+DOB compensates & outperforms Simple Pos PIDF",
                    dobDead.steadyErrDeg <= swSettleTol && dobDead.settleSec < 1.80
                            && dobDead.steadyErrDeg < pidfDead.steadyErrDeg
                            && pidfDead.steadyErrDeg < 6.0,
                    String.format(Locale.US, "DOB(err=%.2f set=%.2f ov=%.2f) PIDF(err=%.2f set=%.2f ov=%.2f)",
                            dobDead.steadyErrDeg, dobDead.settleSec, dobDead.peakOvershootDeg,
                            pidfDead.steadyErrDeg, pidfDead.settleSec, pidfDead.peakOvershootDeg));

            // 3G3: 1.0 s DOB Fault Alert triggers at ~1.0 s under severe deficit & auto-clears after 2.0 s healthy
            FsaTurretCore.Config alertCfg = FsaTurretCore.synthesizeConfig(
                    FsaTurretCore.ActuatorType.DC_MOTOR, dcModel, 0.045, 0.040, 0.60);
            FsaTurretCore alertCore = new FsaTurretCore(alertCfg);
            Plant1kHz severePlant = new Plant1kHz(u -> {
                double mag = Math.abs(u);
                return mag <= 0.045 ? 0.0 : Math.copySign((mag - 0.045) / 0.00235, u);
            }, 0.045, 0.040);
            alertCore.reset(0.0);
            severePlant.reset(0.0);

            double ctrlDt = CTRL_SUBSTEPS * PLANT_DT;
            double prevAng = 0.0;
            double uCmd = 0.0;
            double tAlertFired = Double.NaN;
            double tAlertCleared = Double.NaN;
            boolean prematureAlert = false;
            double tFaultStart = 0.20;
            double tFaultEnd = 2.00;
            for (int k = 0; k < 5500; k++) {
                double t = k * PLANT_DT;
                // Severe deficit: 1-of-2 dead + heavy snagging drag exceeding dMax during [0.20, 2.00) s
                if (t >= tFaultStart && t < tFaultEnd) {
                    severePlant.torqueScale = 0.30;
                    severePlant.cableDragU12 = 0.28;
                } else {
                    severePlant.torqueScale = 1.0;
                    severePlant.cableDragU12 = 0.0;
                }
                if (k % CTRL_SUBSTEPS == 0) {
                    double measAng = severePlant.quantizedAngleDeg();
                    double measW = (k == 0) ? 0.0 : (measAng - prevAng) / ctrlDt;
                    prevAng = measAng;
                    double target = (t >= tFaultStart) ? 60.0 : 0.0;
                    uCmd = alertCore.update(ctrlDt, measAng, measW, target, 0.0, 12.0, 0.0);
                    if (!Double.isFinite(uCmd)) nanOrInfCount++;
                    if (t < tFaultStart + 0.90 && alertCore.isFaultAlertActive()) prematureAlert = true;
                    if (Double.isNaN(tAlertFired) && alertCore.isFaultAlertActive() && t >= tFaultStart) {
                        tAlertFired = t - tFaultStart;
                    }
                    if (!Double.isNaN(tAlertFired) && Double.isNaN(tAlertCleared)
                            && t > tFaultEnd && !alertCore.isFaultAlertActive()) {
                        tAlertCleared = t - tFaultEnd;
                    }
                }
                severePlant.step1kHz(uCmd);
            }
            System.out.printf(Locale.US,
                    "  [3G3 DOB FaultAlert]   tFired=%.2fs tCleared=%.2fs finalActive=%s%n",
                    tAlertFired, tAlertCleared, alertCore.isFaultAlertActive());
            check("3G3 DOB Fault Alert triggers at ~1.0 s under severe deficit & auto-clears after ~2.0 s healthy",
                    !prematureAlert && !Double.isNaN(tAlertFired) && tAlertFired >= 0.95 && tAlertFired <= 1.45
                            && !Double.isNaN(tAlertCleared) && tAlertCleared >= 2.00 && tAlertCleared <= 3.20
                            && !alertCore.isFaultAlertActive(),
                    String.format(Locale.US, "premature=%s tFired=%.2fs tCleared=%.2fs finalActive=%s",
                            prematureAlert, tAlertFired, tAlertCleared, alertCore.isFaultAlertActive()));
        }

        // 3D: Adversarial NaN / Infinity inputs
        double r1 = core.update(Double.NaN, 0.0, 0.0, 45.0, 0.0, 12.0, 0.0);
        double r2 = core.update(0.010, Double.POSITIVE_INFINITY, 0.0, 45.0, 0.0, 12.0, 0.0);
        double r3 = core.update(0.010, 0.0, 0.0, 45.0, Double.NaN, Double.NaN, Double.NEGATIVE_INFINITY);
        if (!Double.isFinite(r1) || !Double.isFinite(r2) || !Double.isFinite(r3)) {
            nanOrInfCount++;
        }
        check("3D Zero NaN/Infinity across all tests & adversarial inputs",
                nanOrInfCount == 0 && r1 == 0.0 && r2 == 0.0 && Double.isFinite(r3),
                "nanOrInfCount=" + nanOrInfCount);
    }

    private static boolean close(double a, double b) {
        return Math.abs(a - b) <= 1e-9 * Math.max(1.0, Math.abs(a));
    }

    private static void check(String name, boolean cond, String detail) {
        if (cond) {
            passed++;
            System.out.println("  [PASS] " + name);
        } else {
            failed++;
            System.out.println("  [FAIL] " + name + " (" + detail + ")");
        }
    }

    public static void main(String[] args) {
        TurretFfModel[] models = runModelCompetitionTests();
        runClosedLoopTests(models[0], models[1], models[2]);
        runSafetyAndJsonTests(models[0], models[1], models[2]);

        System.out.printf(Locale.US, "%n=== SUMMARY: %d PASSED, %d FAILED, %d NaN/Inf ===%n",
                passed, failed, nanOrInfCount);
        if (failed > 0 || nanOrInfCount > 0) {
            System.exit(1);
        }
    }
}
