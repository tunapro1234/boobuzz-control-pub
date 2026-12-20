package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Automated, zero-dependency FTC Shooter Tunar (NO feeder or balls needed!).
 * Drop FsaShooter.java + ShooterTunarOpMode.java into TeamCode, edit the 8 lines below,
 * select "Shooter Tunar" on Driver Station, and press A.
 *
 * Stages:
 *   0 MOTOR    - Single-motor health, encoder & direction check (1 or 2 motors)
 *   1 FF       - Auto-breakaway open-loop sweep -> linear kS, kV fit
 *   2 PLANT    - High-power pulse + step-down -> exact deadTime (L), plantAccel (b0), tau
 *   3 NOISE    - FF-only steady hold -> real encoder noiseStdRpm (feeds HMM ball detector)
 *   4 VALIDATE - Live step + 100 ms drop-recovery shootout: FSA_WRITESTAMP vs FSA_CLASSIC vs SIMC_PI
 *   DONE       - Auto-saves JSON + prints 1-line copy-paste setGains(...) to Driver Station
 *
 * Optional next step: run BallTunarOpMode to measure exact ball drop & duration (otherwise
 * FsaShooter automatically scales to 0.08 * targetRpm out of the box).
 */
@TeleOp(name = "Shooter Tunar", group = "Tunar")
public class ShooterTunarOpMode extends OpMode {
    // ==================== EDIT ONLY THESE 8 LINES ====================
    private static final String  MOTOR_1_NAME     = "shooter1";
    private static final String  MOTOR_2_NAME     = "shooter2"; // "" for 1-motor shooter
    private static final boolean MOTOR_1_REVERSE  = false;
    private static final boolean MOTOR_2_REVERSE  = true;
    private static final double  TICKS_PER_REV    = 28.0;       // 28=YellowJacket, 2048=Cypher, 8192=RevThroughBore
    private static final double  WORKING_RPM_MIN  = 800.0;
    private static final double  WORKING_RPM_MAX  = 1600.0;
    private static final String  OUTPUT_JSON_PATH = FsaShooter.DEFAULT_JSON_PATH;
    // =================================================================

    private enum Stage { IDLE, MOTOR, FF, PLANT, NOISE, VALIDATE, DONE, ABORTED }

    private FsaShooter shooter;
    private Stage stage = Stage.IDLE;
    private int phase;
    private double tPhase, tApply = Double.NaN;
    private String stageDesc = "ready", abortReason = "", saveStatus = "";
    private boolean prevA, prevY;

    // Stage 0: MOTOR
    private double m1Peak, m2Peak, mPeak;

    // Stage 1: FF (auto-breakaway)
    private double ffU;
    private boolean ffBrokenAway;
    private final List<double[]> ffPts = new ArrayList<>();   // {u, rpm, stdRaw, V}
    private final List<double[]> holdBuf = new ArrayList<>(); // {tRel, filt, raw, V}
    private double holdStart, holdSteadySince = Double.NaN;
    private double fitKS = 0.15, fitKV = 0.00025;

    // Stage 2: PLANT
    private double rpmLow, rpmHigh, rpmWork, uL, uH, pulseU;
    private double plantK, plantTau = 0.65, deadTimeSec = 0.055, plantB0 = 3500.0, coastTau = 0.80;
    private double y0Dn, pulseEndT = Double.NaN;
    private int pulseStartIdx;
    private final List<double[]> pulsePre = new ArrayList<>();
    private final List<double[]> pulseWin = new ArrayList<>();
    private final List<double[]> stepWin = new ArrayList<>();

    // Stage 3: NOISE
    private final List<Double> noiseRaw = new ArrayList<>(), noiseFilt = new ArrayList<>();
    private double noiseStdRaw = 14.5, noiseStdFilt = 8.0;

    // Stage 4: VALIDATE (3 candidates)
    private final List<String> candNames = new ArrayList<>();
    private final List<FsaShooter.Config> cands = new ArrayList<>();
    private final List<Double> candScores = new ArrayList<>();
    private final List<double[]> valHi = new ArrayList<>(), valRec = new ArrayList<>();
    private int candIdx;

    private FsaShooter.Config finalCfg;
    private String finalWinnerName = "FSA_WRITESTAMP";

    @Override
    public void init() {
        DcMotorEx m1 = hardwareMap.get(DcMotorEx.class, MOTOR_1_NAME);
        DcMotorEx m2 = (MOTOR_2_NAME != null && !MOTOR_2_NAME.trim().isEmpty())
                ? hardwareMap.get(DcMotorEx.class, MOTOR_2_NAME.trim()) : null;
        VoltageSensor vs = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next() : null;
        shooter = new FsaShooter(m1, m2, TICKS_PER_REV, vs)
                .setDirections(MOTOR_1_REVERSE, MOTOR_2_REVERSE);
        shooter.config().maxRpm = Math.max(2500.0, WORKING_RPM_MAX * 2.0);
        rpmWork = 0.5 * (WORKING_RPM_MIN + WORKING_RPM_MAX);
        rpmLow = Math.max(250.0, 0.65 * WORKING_RPM_MIN);
        rpmHigh = WORKING_RPM_MAX * 0.90;
        telemetry.setMsTransmissionInterval(100);
        showTelemetry();
    }

    @Override
    public void loop() {
        double t = getRuntime();
        boolean aEdge = gamepad1.a && !prevA; prevA = gamepad1.a;
        boolean yEdge = gamepad1.y && !prevY; prevY = gamepad1.y;

        if (yEdge && stage != Stage.IDLE && stage != Stage.DONE && stage != Stage.ABORTED) {
            abort("Stopped by driver (Y)");
        }

        shooter.update();
        if (Double.isNaN(tApply)) tApply = t;

        switch (stage) {
            case IDLE:
            case DONE:
            case ABORTED:
                if (aEdge) startMotor(t);
                break;
            case MOTOR:    stepMotor(t); break;
            case FF:       stepFF(t); break;
            case PLANT:    stepPlant(t); break;
            case NOISE:    stepNoise(t); break;
            case VALIDATE: stepValidate(t); break;
        }
        showTelemetry();
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.stop();
    }

    // ==================== Stage 0: MOTOR ====================
    private void startMotor(double t) {
        enter(Stage.MOTOR, t, "checking motor 1");
        m1Peak = 0.0; m2Peak = 0.0; mPeak = 0.0;
        cmdOpen(0.55, FsaShooter.MotorMask.MOTOR1);
    }

    private void stepMotor(double t) {
        double rpm = shooter.rpm();
        double maxTestRpm = Math.max(450.0, 0.45 * WORKING_RPM_MAX);
        if (phase == 0) {
            if (Math.abs(rpm) > Math.abs(mPeak)) mPeak = rpm;
            double dt = t - tApply;
            if (dt >= 1.10 || (dt >= 0.25 && Math.abs(rpm) >= maxTestRpm)) {
                m1Peak = mPeak; phase = 1; tPhase = t; shooter.stop();
                stageDesc = "coasting after motor 1";
            }
        } else if (phase == 1) {
            if ((t - tPhase >= 0.45 && Math.abs(rpm) < 50.0) || t - tPhase >= 2.8) {
                if (shooter.hasSecondMotor()) {
                    mPeak = 0.0; phase = 2; tPhase = t; stageDesc = "checking motor 2";
                    cmdOpen(0.55, FsaShooter.MotorMask.MOTOR2);
                } else {
                    finishMotor(t);
                }
            }
        } else if (phase == 2) {
            if (Math.abs(rpm) > Math.abs(mPeak)) mPeak = rpm;
            double dt = t - tApply;
            if (dt >= 1.10 || (dt >= 0.25 && Math.abs(rpm) >= maxTestRpm)) {
                m2Peak = mPeak; phase = 3; tPhase = t; shooter.stop();
                stageDesc = "coasting after motor 2";
            }
        } else {
            if ((t - tPhase >= 0.40 && Math.abs(rpm) < 50.0) || t - tPhase >= 2.8) finishMotor(t);
        }
    }

    private void finishMotor(double t) {
        if (m1Peak < -80.0 && (!shooter.hasSecondMotor() || m2Peak < -80.0)) {
            abort("Encoder negative -> flip MOTOR_1_REVERSE" + (shooter.hasSecondMotor() ? " & MOTOR_2_REVERSE" : ""));
            return;
        }
        if (m1Peak < 80.0) {
            abort(m1Peak <= -80.0 ? "Motor 1 reversed -> flip MOTOR_1_REVERSE" : "Motor 1 / encoder dead -> check wiring");
            return;
        }
        if (shooter.hasSecondMotor()) {
            if (m2Peak <= -80.0) { abort("Motor 2 reversed -> flip MOTOR_2_REVERSE"); return; }
            if (m2Peak < 80.0) { abort("Motor 2 dead -> check wiring/belt"); return; }
            double ratio = m2Peak / m1Peak;
            if (ratio < 0.65 || ratio > 1.55) {
                abort(String.format(Locale.US, "Motor mismatch m2/m1=%.2f -> check belt/wiring", ratio));
                return;
            }
        }
        startFF(t);
    }

    // ==================== Stage 1: FF (Auto-Breakaway) ====================
    private void startFF(double t) {
        enter(Stage.FF, t, "probing breakaway");
        ffPts.clear(); ffBrokenAway = false; ffU = 0.10;
        cmdOpenU(ffU);
        resetHold(t);
    }

    private void stepFF(double t) {
        double rpm = shooter.rpm(), raw = shooter.rawRpm(), v = shooter.batteryVoltage();
        if (!ffBrokenAway) {
            stageDesc = String.format(Locale.US, "breakaway u=%.2f", ffU);
            if (rpm > 120.0) {
                ffBrokenAway = true; resetHold(t);
            } else if (t - holdStart >= 0.70) {
                ffU += 0.05;
                if (ffU > 0.75) { abort("Wheel did not spin at u=0.75 -> check motor/encoder"); return; }
                cmdOpenU(ffU); resetHold(t);
            }
            return;
        }
        stageDesc = String.format(Locale.US, "sweep u=%.2f (%d pts)", ffU, ffPts.size());
        if (!addHold(t, rpm, raw, v)) return;

        double[] st = holdStats();
        ffPts.add(new double[]{ffU, st[0], st[1], st[2]});
        if (st[0] < -80.0) { abort("RPM went negative during FF sweep"); return; }

        double nextU = ffU + 0.05;
        boolean hitCeiling = st[0] >= WORKING_RPM_MAX * 1.25 && ffPts.size() >= 4;
        if (nextU > 0.955 || hitCeiling) finishFF(t);
        else { ffU = nextU; cmdOpenU(ffU); resetHold(t); }
    }

    private void finishFF(double t) {
        double[] fit = fitLine(ffPts, WORKING_RPM_MIN, WORKING_RPM_MAX);
        if (fit == null) fit = fitLine(ffPts, 0.5 * WORKING_RPM_MIN, 1.25 * WORKING_RPM_MAX);
        if (fit == null) fit = fitLine(ffPts, 150.0, 1e6);
        if (fit == null) { abort("FF fit failed (<3 steady points)"); return; }
        fitKS = Math.max(0.0, fit[0]);
        fitKV = fit[1];
        double maxFeasible = Math.max(WORKING_RPM_MIN + 150.0, (0.92 - fitKS) / fitKV);
        rpmHigh = Math.min(WORKING_RPM_MAX * 0.92, maxFeasible);
        rpmLow = Math.min(rpmHigh - 150.0, Math.max(250.0, 0.65 * WORKING_RPM_MIN));
        rpmWork = Range.clip(0.5 * (WORKING_RPM_MIN + WORKING_RPM_MAX), rpmLow + 80.0, rpmHigh);
        startPlant(t);
    }

    // ==================== Stage 2: PLANT (Pulse + Step-Down) ====================
    private void startPlant(double t) {
        enter(Stage.PLANT, t, "cooling to base RPM");
        pulsePre.clear(); pulseWin.clear(); stepWin.clear();
        pulseEndT = Double.NaN;
        uL = Range.clip(uFor(rpmLow), 0.10, 0.80);
        uH = Range.clip(uFor(rpmHigh), Math.min(0.92, uL + 0.12), 0.92);
        pulseU = Range.clip(Math.max(0.88, uL + 0.30), 0.50, 0.95);
        phase = (shooter.rpm() > rpmLow + 80.0) ? -1 : 0;
        if (phase < 0) cmdOpen(0.0, FsaShooter.MotorMask.BOTH);
        else { cmdOpenU(uL); resetHold(t); stageDesc = "settling base RPM"; }
    }

    private void stepPlant(double t) {
        double rpm = shooter.rpm(), raw = shooter.rawRpm(), v = shooter.batteryVoltage();
        if (phase < 0) {
            stepWin.add(new double[]{t - tPhase, raw});
            if (rpm <= rpmLow + 60.0 || t - tPhase >= 5.0) {
                estimateCoastTau(stepWin);
                stepWin.clear(); phase = 0; tPhase = t; stageDesc = "settling base RPM";
                cmdOpenU(uL); resetHold(t);
            }
            return;
        }
        if (phase == 0) {
            pulsePre.add(new double[]{t, raw, shooter.power(), v});
            if (pulsePre.size() > 12) pulsePre.remove(0);
            if (!addHold(t, rpm, raw, v)) return;
            pulseWin.clear(); pulseWin.addAll(pulsePre);
            pulseStartIdx = pulseWin.size();
            phase = 1; tPhase = t; stageDesc = "high-power pulse ID";
            cmdOpenU(pulseU);
            return;
        }
        if (phase == 1) {
            pulseWin.add(new double[]{t, raw, shooter.power(), v});
            if (t - tApply >= 0.40 || rpm >= rpmHigh) {
                pulseEndT = t; phase = 2; tPhase = t; stepWin.clear();
                stageDesc = "settling high RPM";
                cmdOpenU(uH);
            }
            return;
        }
        if (phase == 2) {
            if (!Double.isNaN(pulseEndT) && t - pulseEndT <= 0.25) {
                pulseWin.add(new double[]{t, raw, shooter.power(), v});
            }
            stepWin.add(new double[]{t - tApply, raw});
            if (t - tApply < 2.0) return;
            y0Dn = meanFrom(stepWin, 1.5, 1);
            phase = 3; tPhase = t; stepWin.clear();
            stageDesc = "step-down K/tau ID";
            cmdOpenU(uL);
            return;
        }
        stepWin.add(new double[]{t - tApply, raw});
        if (t - tApply < 2.2) return;

        double yInf = meanFrom(stepWin, 1.6, 1);
        double[] dnFit = fitStep(stepWin, y0Dn, yInf);
        plantK = (uH - uL) > 1e-4 ? Math.max(100.0, (y0Dn - yInf) / (uH - uL)) : (1.0 / fitKV);
        plantTau = dnFit[0];
        double fopdtB0 = plantK / Math.max(0.05, plantTau);
        double[] pFit = fitPulse(pulseWin, pulseStartIdx, fitKS, fitKV, fopdtB0, coastTau);
        if (pFit != null && pFit[2] < Math.max(85.0, 0.08 * rpmHigh)) {
            deadTimeSec = pFit[0]; plantB0 = pFit[1];
        } else {
            deadTimeSec = Range.clip(dnFit[1], 0.025, 0.140);
            plantB0 = Range.clip(fopdtB0, 400.0, 25000.0);
        }
        startNoise(t);
    }

    // ==================== Stage 3: NOISE ====================
    private void startNoise(double t) {
        enter(Stage.NOISE, t, String.format(Locale.US, "FF hold @ %.0f RPM", rpmWork));
        noiseRaw.clear(); noiseFilt.clear();
        FsaShooter.Config ffOnly = makeBaseConfig();
        ffOnly.kP = 0.0; ffOnly.kI = 0.0; ffOnly.kQ = 0.0; ffOnly.deadTimeSec = 0.0;
        ffOnly.ballDetectionEnabled = false;
        shooter.setConfig(ffOnly);
        shooter.resetController();
        shooter.setTargetRpm(rpmWork);
        tApply = t;
    }

    private void stepNoise(double t) {
        double el = t - tApply;
        if (el < 2.4) return;
        noiseRaw.add(shooter.rawRpm());
        noiseFilt.add(shooter.rpm());
        if (el < 4.9) return;
        noiseStdRaw = Range.clip(std(noiseRaw), 3.0, 120.0);
        noiseStdFilt = Range.clip(std(noiseFilt), 2.0, 80.0);
        buildCandidatesAndValidate(t);
    }

    // ==================== Stage 4: VALIDATE (3 Candidates) ====================
    private void buildCandidatesAndValidate(double t) {
        candNames.clear(); cands.clear(); candScores.clear();

        double dead = Range.clip(deadTimeSec, 0.025, 0.140);
        double noiseEff = Math.max(2.0, noiseStdFilt / 1.5);
        double kpFsa = Math.min(1.0 / (plantB0 * 0.095), 0.018 / noiseEff);
        double headroom = Math.max(0.20, 1.0 - (fitKS + fitKV * rpmHigh));
        double kqFull = Math.min(headroom / (25.0 * 25.0), 0.11 / Math.max(50.0, plantB0 * dead));

        // 1. FSA_WRITESTAMP (winning law: 0.30x kQ baked in + HMM WriteStamp ON)
        FsaShooter.Config cWs = makeBaseConfig();
        cWs.kP = kpFsa; cWs.kI = 0.0005; cWs.kQ = 0.30 * kqFull;
        cWs.deadTimeSec = dead; cWs.plantAccel = plantB0; cWs.ballDetectionEnabled = true;

        // 2. FSA_CLASSIC (full kQ, WriteStamp OFF)
        FsaShooter.Config cCl = makeBaseConfig();
        cCl.kP = kpFsa; cCl.kI = 0.0005; cCl.kQ = kqFull;
        cCl.deadTimeSec = dead; cCl.plantAccel = plantB0; cCl.ballDetectionEnabled = false;

        // 3. SIMC_PI (classical IMC/SIMC PI, no FSA)
        double lam = Math.max(3.0 * dead, 0.35 * plantTau);
        double kpPi = Math.min(plantTau / (plantK * (lam + dead)), 0.010 / Math.max(2.0, noiseStdFilt));
        double tiPi = Math.max(0.10, Math.min(plantTau, 4.0 * (lam + dead)));
        FsaShooter.Config cPi = makeBaseConfig();
        cPi.kP = kpPi; cPi.kI = kpPi / tiPi; cPi.kQ = 0.0;
        cPi.deadTimeSec = 0.0; cPi.plantAccel = plantB0; cPi.ballDetectionEnabled = false;

        candNames.add("FSA_WRITESTAMP"); cands.add(cWs);
        candNames.add("FSA_CLASSIC");    cands.add(cCl);
        candNames.add("SIMC_PI");        cands.add(cPi);

        candIdx = 0;
        enter(Stage.VALIDATE, t, "1/3 FSA_WRITESTAMP (base)");
        startValidateCandidate(t);
    }

    private void startValidateCandidate(double t) {
        phase = 0; valHi.clear(); valRec.clear();
        shooter.setConfig(cands.get(candIdx));
        shooter.resetController();
        shooter.setTargetRpm(rpmLow);
        tApply = t;
    }

    private void stepValidate(double t) {
        double el = t - tApply;
        String pName = phase == 0 ? "base" : phase == 1 ? "step" : phase == 2 ? "100ms drop" : "recover";
        stageDesc = String.format(Locale.US, "%d/%d %s (%s)", candIdx + 1, cands.size(), candNames.get(candIdx), pName);

        boolean over = phase > 0 && shooter.rpm() > rpmHigh + Math.max(120.0, 0.15 * rpmHigh);
        if (phase == 1) valHi.add(new double[]{el, shooter.rpm(), shooter.power()});
        if (phase == 3) valRec.add(new double[]{el, shooter.rpm(), shooter.power()});

        double dur = phase == 0 ? 1.8 : phase == 1 ? 2.2 : phase == 2 ? 0.100 : 1.8;
        if (!over && el < dur) return;

        if (!over && phase == 0) { phase = 1; valHi.clear(); shooter.setTargetRpm(rpmHigh); tApply = t; return; }
        if (!over && phase == 1) { phase = 2; shooter.setOpenLoopPower(0.0); tApply = t; return; }
        if (!over && phase == 2) { phase = 3; valRec.clear(); shooter.setTargetRpm(rpmHigh); tApply = t; return; }

        candScores.add(over ? Double.POSITIVE_INFINITY : scoreCandidate(valHi, valRec, rpmHigh));
        if (++candIdx < cands.size()) {
            startValidateCandidate(t);
        } else {
            finishAndSave(t);
        }
    }

    private void finishAndSave(double t) {
        shooter.stop();
        int bestIdx = 0;
        for (int i = 1; i < candScores.size(); i++) {
            if (candScores.get(i) < candScores.get(bestIdx)) bestIdx = i;
        }
        finalWinnerName = candNames.get(bestIdx);
        finalCfg = cands.get(bestIdx);
        finalCfg.noiseStdRpm = noiseStdRaw;
        finalCfg.expectedBallDropRpm = 0.0; // auto 0.08 * targetRpm (override anytime via BallTunarOpMode)
        finalCfg.ballDurationSec = 0.080;
        finalCfg.ballDetectionEnabled = true;
        finalCfg.faultAutoRepairEnabled = false;
        boolean ok = finalCfg.saveJson(OUTPUT_JSON_PATH);
        saveStatus = (ok ? "SAVED -> " : "SAVE FAIL -> ") + OUTPUT_JSON_PATH;
        enter(Stage.DONE, t, "complete");
    }

    // ==================== Ultra-Clean 5-Line Driver Station Telemetry ====================
    private void showTelemetry() {
        if (stage == Stage.DONE && finalCfg != null) {
            telemetry.addData("Status", "DONE | Winner: " + finalWinnerName);
            telemetry.addData("Scores", String.format(Locale.US, "WS %.2f | CL %.2f | PI %.2f",
                    candScores.get(0), candScores.get(1), candScores.get(2)));
            telemetry.addData("Plant", String.format(Locale.US, "L %.0fms b0 %.0f noise %.1f (ball: auto 8%%)",
                    finalCfg.deadTimeSec * 1000.0, finalCfg.plantAccel, finalCfg.noiseStdRpm));
            telemetry.addData("JSON", saveStatus);
            telemetry.addData("Copy", String.format(Locale.US,
                    "shooter.setGains(%.4f, %.7f, %.6f, %.6f, %.6f, %.4f, %.0f);",
                    finalCfg.kS, finalCfg.kV, finalCfg.kP, finalCfg.kI, finalCfg.kQ,
                    finalCfg.deadTimeSec, finalCfg.plantAccel));
            telemetry.update();
            return;
        }
        if (stage == Stage.ABORTED) {
            telemetry.addData("Status", "ABORTED");
            telemetry.addData("Reason", abortReason);
            telemetry.addData("Action", "Fix issue, then press A to retry");
            telemetry.update();
            return;
        }
        telemetry.addData("Stage", stageLabel() + " - " + stageDesc);
        telemetry.addData("Live", String.format(Locale.US, "RPM %.0f  pwr %.2f  V %.1f",
                shooter.rpm(), shooter.power(), shooter.batteryVoltage()));
        telemetry.addData("Action", stage == Stage.IDLE
                ? "Press A to start Shooter Tunar (no balls needed)"
                : "Running... Press Y to emergency stop");
        telemetry.update();
    }

    private String stageLabel() {
        switch (stage) {
            case IDLE:     return "[0/4] IDLE";
            case MOTOR:    return "[0/4] MOTOR";
            case FF:       return "[1/4] FF";
            case PLANT:    return "[2/4] PLANT";
            case NOISE:    return "[3/4] NOISE";
            case VALIDATE: return "[4/4] VALIDATE";
            default:       return stage.name();
        }
    }

    // ==================== Helpers & Fitters ====================
    private void enter(Stage s, double t, String desc) {
        stage = s; phase = 0; tPhase = t; tApply = t; stageDesc = desc;
    }

    private void abort(String why) {
        shooter.stop(); stage = Stage.ABORTED; abortReason = why;
    }

    private void cmdOpen(double p, FsaShooter.MotorMask mask) {
        shooter.setOpenLoopPower(p, mask); tApply = Double.NaN;
    }

    private void cmdOpenU(double u12) {
        double v = Range.clip(shooter.batteryVoltage(), 8.0, 14.5);
        shooter.setOpenLoopPower(Range.clip(u12 * 12.0 / v, -1.0, 1.0));
        tApply = Double.NaN;
    }

    private double uFor(double rpm) { return fitKS + fitKV * rpm; }

    private FsaShooter.Config makeBaseConfig() {
        FsaShooter.Config c = new FsaShooter.Config();
        c.kS = fitKS; c.kV = fitKV; c.deadTimeSec = deadTimeSec; c.plantAccel = plantB0;
        c.coastTauSec = coastTau; c.noiseStdRpm = noiseStdRaw;
        c.maxRpm = Math.max(2500.0, WORKING_RPM_MAX * 2.0);
        return c;
    }

    private void resetHold(double t) {
        holdBuf.clear(); holdStart = t; holdSteadySince = Double.NaN;
    }

    private boolean addHold(double t, double filt, double raw, double v) {
        double tr = t - holdStart;
        holdBuf.add(new double[]{tr, filt, raw, v});
        if (tr < 1.5) return false;
        double sl = slopeFrom(holdBuf, tr - 0.5);
        double tol = Math.max(15.0, 0.015 * Math.abs(filt));
        if (Math.abs(sl) < tol) { if (Double.isNaN(holdSteadySince)) holdSteadySince = t; }
        else holdSteadySince = Double.NaN;
        return (!Double.isNaN(holdSteadySince) && t - holdSteadySince >= 0.8) || tr >= 4.5;
    }

    private double[] holdStats() {
        double tEnd = holdBuf.get(holdBuf.size() - 1)[0];
        List<Double> r = new ArrayList<>(), v = new ArrayList<>();
        for (double[] x : holdBuf) if (x[0] >= tEnd - 0.8) { r.add(x[2]); v.add(x[3]); }
        return new double[]{mean(r), std(r), mean(v)};
    }

    private void estimateCoastTau(List<double[]> s) {
        if (s.size() < 8) return;
        double w0 = s.get(0)[1], w1 = s.get(s.size() - 1)[1], dt = s.get(s.size() - 1)[0] - s.get(0)[0];
        if (w0 > w1 + 120.0 && w1 > 100.0 && dt > 0.20) {
            coastTau = Range.clip(dt / Math.log(w0 / w1), 0.25, 2.50);
        }
    }

    private static double[] fitLine(List<double[]> pts, double lo, double hi) {
        double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (double[] p : pts) {
            boolean unsat = p[3] <= 1.0 || p[0] * 12.0 / p[3] < 0.97;
            if (p[1] >= lo && p[1] <= hi && unsat) {
                n++; sx += p[1]; sy += p[0]; sxx += p[1] * p[1]; sxy += p[1] * p[0];
            }
        }
        if (n < 3) return null;
        double den = n * sxx - sx * sx;
        if (Math.abs(den) < 1e-9) return null;
        double kv = (n * sxy - sx * sy) / den, ks = (sy - kv * sx) / n;
        if (kv <= 0.0) return null;
        return new double[]{ks, kv};
    }

    private static double[] fitStep(List<double[]> s, double y0, double yInf) {
        double best = Double.MAX_VALUE, bt = 0.5, bth = 0.05, dy = yInf - y0;
        for (int i = 0; i <= 15; i++) {
            double th = i * 0.010;
            for (int j = 0; j < 26; j++) {
                double tau = 0.03 * Math.pow(80.0, j / 25.0);
                double sse = stepSse(s, y0, dy, tau, th);
                if (sse < best) { best = sse; bt = tau; bth = th; }
            }
        }
        double thLo = Math.max(0.0, bth - 0.015), thHi = Math.min(0.15, bth + 0.015);
        double tLo = Math.max(0.03, bt * 0.7), tHi = Math.min(2.5, bt * 1.4);
        for (int i = 0; i <= 10; i++) {
            double th = thLo + (thHi - thLo) * i / 10.0;
            for (int j = 0; j < 20; j++) {
                double tau = tLo * Math.pow(tHi / tLo, j / 19.0);
                double sse = stepSse(s, y0, dy, tau, th);
                if (sse < best) { best = sse; bt = tau; bth = th; }
            }
        }
        return new double[]{bt, bth, Math.sqrt(best / Math.max(1, s.size()))};
    }

    private static double stepSse(List<double[]> s, double y0, double dy, double tau, double th) {
        double sse = 0.0;
        for (double[] p : s) {
            double m = p[0] <= th ? y0 : y0 + dy * (1.0 - Math.exp(-(p[0] - th) / tau));
            double e = p[1] - m; sse += e * e;
        }
        return sse;
    }

    private static double[] fitPulse(List<double[]> s, int startIdx, double kS, double kV,
                                     double b0Guess, double cTau) {
        if (s.size() - startIdx < 10 || startIdx < 1) return null;
        int n = s.size();
        double[] ts = new double[n], rr = new double[n], pw = new double[n], ue = new double[n];
        for (int i = 0; i < n; i++) {
            double[] r = s.get(i);
            ts[i] = r[0]; rr[i] = r[1]; pw[i] = r[2];
            ue[i] = r[2] * Range.clip(r[3] > 1.0 ? r[3] : 12.0, 8.0, 14.5) / 12.0;
        }
        int p0 = Math.max(0, startIdx - 5);
        double w0 = 0.0;
        for (int i = p0; i < startIdx; i++) w0 += rr[i];
        w0 /= (startIdx - p0);

        double bMin = Range.clip(0.30 * b0Guess, 350.0, 12000.0);
        double bMax = Range.clip(2.60 * b0Guess, bMin + 500.0, 26000.0);
        double best = Double.MAX_VALUE, bestL = 0.055, bestB = b0Guess;
        for (int i = 0; i <= 22; i++) {
            double L = 0.025 + i * 0.005;
            for (int j = 0; j <= 24; j++) {
                double b = bMin + (bMax - bMin) * j / 24.0;
                double sse = pulseSse(ts, rr, pw, ue, startIdx, w0, kS, kV, L, b, cTau);
                if (sse < best) { best = sse; bestL = L; bestB = b; }
            }
        }
        double lLo = Math.max(0.020, bestL - 0.010), lHi = Math.min(0.145, bestL + 0.010);
        double bLo = Math.max(bMin, bestB * 0.85), bHi = Math.min(bMax, bestB * 1.15);
        for (int i = 0; i <= 10; i++) {
            double L = lLo + (lHi - lLo) * i / 10.0;
            for (int j = 0; j <= 14; j++) {
                double b = bLo + (bHi - bLo) * j / 14.0;
                double sse = pulseSse(ts, rr, pw, ue, startIdx, w0, kS, kV, L, b, cTau);
                if (sse < best) { best = sse; bestL = L; bestB = b; }
            }
        }
        return new double[]{bestL, bestB, Math.sqrt(best / Math.max(1, n - startIdx))};
    }

    private static double pulseSse(double[] ts, double[] rr, double[] pw, double[] ue,
                                   int startIdx, double w0, double kS, double kV,
                                   double L, double b0, double cTau) {
        double wm = w0, sse = 0.0;
        int cur = 0;
        for (int j = startIdx; j < ts.length; j++) {
            double dt = ts[j] - ts[j - 1];
            if (dt <= 0.0) continue;
            double tq = ts[j] - L;
            while (cur + 1 < ts.length - 1 && ts[cur + 1] <= tq) cur++;
            double pDel = tq <= ts[0] ? pw[0] : pw[cur];
            double uDel = tq <= ts[0] ? ue[0] : ue[cur];
            double dw = pDel <= 1e-4 ? (-wm / cTau) : b0 * (uDel - (kS + kV * wm));
            wm = Math.max(0.0, wm + dw * dt);
            double e = rr[j] - wm; sse += e * e;
        }
        return sse;
    }

    private static double scoreCandidate(List<double[]> hi, List<double[]> rec, double tgt) {
        if (hi.isEmpty() || rec.isEmpty()) return Double.POSITIVE_INFINITY;
        double maxHi = -1e9, minRec = 1e9, tMin = 0.0, recTime = 2.0, recMax = -1e9, iae = 0.0;
        List<Double> fTail = new ArrayList<>(), pTail = new ArrayList<>();
        for (double[] s : hi) {
            if (s[1] > maxHi) maxHi = s[1];
            if (s[0] >= 1.2) { fTail.add(s[1]); pTail.add(s[2]); }
        }
        int minIdx = 0;
        for (int i = 0; i < rec.size(); i++) {
            double[] s = rec.get(i);
            if (s[0] <= 0.35 && s[1] < minRec) { minRec = s[1]; tMin = s[0]; minIdx = i; }
            if (i > 0 && s[0] <= 0.60) iae += Math.max(0.0, tgt - s[1]) * Math.max(0.0, s[0] - rec.get(i - 1)[0]);
            if (s[0] >= 1.0) { fTail.add(s[1]); pTail.add(s[2]); }
        }
        for (int i = minIdx; i < rec.size(); i++) {
            double[] s = rec.get(i);
            if (recTime >= 1.99 && s[1] >= tgt - 25.0) recTime = s[0] - tMin;
            if (s[0] >= tMin + 0.08 && s[1] > recMax) recMax = s[1];
        }
        double steady = mean(fTail);
        double stOv = Math.max(0.0, maxHi - Math.max(tgt, steady));
        double dropOv = recMax > -1e8 ? Math.max(0.0, recMax - Math.max(tgt, steady)) : 0.0;
        double drop = Math.max(40.0, tgt - minRec);
        double stdP = std(pTail), stdR = std(fTail);
        double chatter = 10.0 * stdP + 250.0 * Math.pow(Math.max(0.0, stdP - 0.03), 2);
        return 12.0 * (recTime * (140.0 / drop)) + 0.05 * (iae * (140.0 / drop))
                + 0.02 * stOv + 0.005 * Math.pow(Math.max(0.0, stOv - 10.0), 2)
                + 0.10 * dropOv + 0.008 * dropOv * dropOv
                + 0.04 * Math.abs(steady - tgt) + 0.04 * stdR + chatter;
    }

    private static double mean(List<Double> v) {
        if (v.isEmpty()) return 0.0;
        double s = 0.0; for (double x : v) s += x; return s / v.size();
    }

    private static double std(List<Double> v) {
        if (v.size() < 2) return 0.0;
        double m = mean(v), s = 0.0;
        for (double x : v) s += (x - m) * (x - m);
        return Math.sqrt(s / (v.size() - 1));
    }

    private static double meanFrom(List<double[]> s, double from, int col) {
        List<Double> v = new ArrayList<>();
        for (double[] x : s) if (x[0] >= from) v.add(x[col]);
        return mean(v);
    }

    private static double slopeFrom(List<double[]> s, double from) {
        double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (double[] p : s) if (p[0] >= from) { n++; sx += p[0]; sy += p[1]; sxx += p[0] * p[0]; sxy += p[0] * p[1]; }
        double den = n * sxx - sx * sx;
        return n < 3 || den <= 0.0 ? Double.MAX_VALUE : (n * sxy - sx * sy) / den;
    }
}
