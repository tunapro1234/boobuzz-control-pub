package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Standalone, safety-gated FTC Turret Tunar (supports BOTH CR-servo and DC-motor turrets; zero
 * external dependencies).
 *
 * <p><b>SAFETY FIRST:</b> Before running, edit {@link #SAFE_SWEEP_BOUND}, {@link #HARD_ABORT_BOUND},
 * {@link #MIN_ANGLE_DEG}, {@link #MAX_ANGLE_DEG}, and (if applicable) {@link #HOOD_SERVO_NAME} /
 * {@link #HOOD_CLEARANCE_POS} to match your physical turret hard stops and cable clearances!
 *
 * <p>Procedure: select "TurretTunar" on the Driver Station, align turret to FRONT (0 deg) by hand
 * at INIT, press START, then press A to arm &amp; run (B or Y = instant E-stop at any moment).
 *
 * <p>Stages (all motions strictly bounded inside +-SAFE_SWEEP_BOUND, auto-centering between tests):
 * <ol>
 *   <li>BREAKOUT   - Fine power ramp (+ and -) to detect uBreakout and omegaMinMoveDegS</li>
 *   <li>FF_SWEEP   - Multi-level steady-state speed sweep (+ and -) -> TurretFfModel.fitDirection
 *                    parametric model competition (LINEAR vs RATIONAL via BIC + Gall's Law)</li>
 *   <li>STEP_ID    - Open-loop step response -> identifies tauSec and deadTimeSec (L)</li>
 *   <li>VALIDATE   - Auto-synthesizes kPVel, kPPos, aBrakeDegS2 across 3 a_brake softness
 *                    candidates (0.45, 0.60, 0.75 of physical limit), validates +-VAL_STEP_DEG steps
 *                    scoring settle speed + overshoot + power smoothness (TV_u = sum|du|),
 *                    then atomically writes healthy {@value FsaTurretCore#DEFAULT_JSON_PATH}</li>
 *   <li>FAULT_TEST - In-memory sabotaged-FF head-to-head: Cascade+DOB vs Simple Pos PIDF
 *                    (NEVER overwrites the saved healthy JSON on disk)</li>
 *   <li>DONE       - Reports saved healthy config &amp; FaultTest metrics (X = retest faults, A = full rerun)</li>
 * </ol>
 */
@TeleOp(name = "TurretTunar", group = "Tunar")
public class TurretTunarOpMode extends OpMode {
    // ==================== EDIT THESE HARDWARE & SAFETY CONSTANTS ====================
    private static final FsaTurretCore.ActuatorType ACTUATOR_TYPE = FsaTurretCore.ActuatorType.CR_SERVO;

    // CR_SERVO mode (used when ACTUATOR_TYPE == CR_SERVO)
    private static final String  SERVO_1_NAME        = "turret1";
    private static final boolean SERVO_1_REVERSE     = false;
    private static final String  SERVO_2_NAME        = "turret2"; // "" for single CR servo
    private static final boolean SERVO_2_REVERSE     = false;

    // DC_MOTOR mode (used when ACTUATOR_TYPE == DC_MOTOR)
    private static final String  MOTOR_NAME          = "turretMotor";
    private static final boolean MOTOR_REVERSE       = false;

    // Turret encoder (motor port where Through Bore or motor encoder is wired)
    private static final String  ENCODER_PORT_NAME   = "turretEncoder";
    private static final boolean ENCODER_REVERSE     = false;
    private static final double  TICKS_PER_DEG       = 124.6;     // encoder ticks per turret degree

    // CRITICAL SAFETY BOUNDS — set strictly inside your physical hard stops / cable limits!
    private static final double  MIN_ANGLE_DEG       = -140.0;    // saved soft limit min (deg)
    private static final double  MAX_ANGLE_DEG       = 140.0;     // saved soft limit max (deg)
    private static final double  SAFE_SWEEP_BOUND    = 120.0;     // Tunar sweep bound (+-deg)
    private static final double  HARD_ABORT_BOUND    = 132.0;     // instant E-stop bound (+-deg)
    private static final double  VAL_STEP_DEG        = 60.0;      // validation step size (<= 0.55*SAFE_SWEEP_BOUND)

    // Optional hood clearance servo (moved ONLY after pressing A, never in init())
    private static final String  HOOD_SERVO_NAME     = "";        // "" = no hood interference
    private static final double  HOOD_CLEARANCE_POS  = 0.35;      // safe hood angle that clears turret rotation

    private static final double  FAULT_CONFIRM_SEC   = 1.0;
    private static final double  FAULT_CLEAR_SEC     = 2.0;
    private static final double  FAULT_DOB_FRAC      = 0.80;
    private static final String  OUTPUT_JSON_PATH    = FsaTurretCore.DEFAULT_JSON_PATH;
    // ================================================================================

    private static final double NOMINAL_VOLTAGE = 12.0;
    private static final double MIN_VOLTAGE = 8.0;
    private static final double MAX_VOLTAGE = 14.5;
    private static final double WRITE_DEADBAND = 4e-4;

    private static final double[] SWEEP_FRACS = {0.0, 0.08, 0.16, 0.28, 0.42, 0.58, 0.76, 0.94};
    private static final double[] BRAKE_SOFTNESS = {0.45, 0.60, 0.75};

    private enum Stage { IDLE, CENTER, BREAKOUT, FF_SWEEP, STEP_ID, VALIDATE, FAULT_TEST, DONE, ABORTED }

    // Hardware
    private CRServo servo1;
    private CRServo servo2;
    private DcMotorEx driveMotor;
    private DcMotorEx encoder;
    private Servo hood;
    private VoltageSensor voltageSensor;
    private boolean actuatorCommanded = false;
    private double lastWrittenPower = Double.NaN;

    // Sensor state
    private int zeroTicks;
    private double angleDeg, omegaDegS, rawOmegaDegS, batteryV = NOMINAL_VOLTAGE;
    private double prevAngleDeg, prevLoopT = Double.NaN;
    private double lastVoltagePollT = -10.0;
    private double currentCmdPower = 0.0;

    // State machine
    private Stage stage = Stage.IDLE;
    private Stage nextAfterCenter = Stage.IDLE;
    private double centerTargetDeg = 0.0;
    private double tStage = 0.0, tPhase = 0.0;
    private String stageDesc = "ready";
    private String abortReason = "";
    private String saveStatus = "";
    private boolean prevA, prevX, prevEstop;

    // Stage 1: BREAKOUT (+ then -)
    private int dirSign = 1;
    private double probeU = 0.02;
    private double breakoutPosU = 0.05, breakoutNegU = 0.05;
    private double minMovePosW = 0.0, minMoveNegW = 0.0;
    private double probeHoldStart = 0.0;
    private final List<Double> probeOmegaBuf = new ArrayList<>();

    // Stage 2: FF_SWEEP (+ then -)
    private int sweepIdx = 0;
    private final List<Double> sweepPosU = new ArrayList<>(), sweepPosW = new ArrayList<>();
    private final List<Double> sweepNegU = new ArrayList<>(), sweepNegW = new ArrayList<>();
    private final List<Double> steadyWBuf = new ArrayList<>(), steadyUBuf = new ArrayList<>();
    private double sweepStepStart = 0.0;
    private TurretFfModel fittedModel = new TurretFfModel();

    // Stage 3: STEP_ID
    private final List<double[]> stepSamples = new ArrayList<>();
    private double stepPowerU = 0.50;
    private double identifiedTauSec = 0.045;
    private double identifiedDeadTimeSec = 0.040;

    // Stage 4: VALIDATE
    private final List<FsaTurretCore.Config> valConfigs = new ArrayList<>();
    private final double[] valScores = new double[BRAKE_SOFTNESS.length];
    private int valCandIdx = 0;
    private int valLegIdx = 0;
    private FsaTurretCore valCore;
    private double valLegStartT = 0.0;
    private double valTargetDeg = 0.0;
    private double valStartDeg = 0.0;
    private double valPeakOvershoot = 0.0;
    private double valSettleSec = 1.6;
    private double valSettledSince = Double.NaN;
    private double valPrevU = 0.0;
    private double valTvU = 0.0;
    private double valLegScoreSum = 0.0;

    private FsaTurretCore.Config winningConfig;
    private FsaTurretCore.Config savedConfig;
    private boolean savedOk = false;
    private double winningSoftness = 0.60;

    // Stage 5: FAULT_TEST (in-memory sabotaged FF: Cascade+DOB vs Simple Pos PIDF; never written to disk)
    private FsaTurretCore.Config faultBadCfg;
    private FsaTurretCore faultCore;
    private int faultSubPhase = 0; // 0 = Cascade+DOB, 1 = Simple Pos PIDF
    private int faultLegIdx = 0;   // 0: 0 -> +45 deg, 1: +45 -> 0 deg
    private double faultLegStartT = 0.0;
    private double faultStartDeg = 0.0;
    private double faultTargetDeg = 0.0;
    private double faultLegSettleSec = 2.2;
    private double faultLegSettledSince = Double.NaN;
    private double faultLegPeakOver = 0.0;
    private double faultTailErrSum = 0.0;
    private int faultTailErrCnt = 0;
    private double faultSubSettleSum = 0.0;
    private double dobSettleSec = Double.NaN;
    private double dobFinalErrDeg = Double.NaN;
    private double dobMaxOverDeg = 0.0;
    private double dobPeakDHat = 0.0;
    private boolean dobFaultAlertFired = false;
    private double pidfSettleSec = Double.NaN;
    private double pidfFinalErrDeg = Double.NaN;
    private double pidfMaxOverDeg = 0.0;
    private boolean faultTestDone = false;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        encoder = hardwareMap.get(DcMotorEx.class, ENCODER_PORT_NAME);
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        voltageSensor = selectVoltageSensor();

        bindActuator();
        if (HOOD_SERVO_NAME != null && !HOOD_SERVO_NAME.trim().isEmpty()) {
            hood = hardwareMap.get(Servo.class, HOOD_SERVO_NAME.trim());
        }

        // G304.H compliant: never energize servos, motors, or hood during INIT
        actuatorCommanded = false;
        lastWrittenPower = Double.NaN;
        currentCmdPower = 0.0;
        zeroTicks = encoder.getCurrentPosition();
        prevAngleDeg = 0.0;
        angleDeg = 0.0;
        omegaDegS = 0.0;
        rawOmegaDegS = 0.0;

        telemetry.setMsTransmissionInterval(100);
        showTelemetry();
    }

    @Override
    public void loop() {
        double t = getRuntime();
        double dt = Double.isNaN(prevLoopT) ? 0.0 : Math.max(0.0, t - prevLoopT);
        prevLoopT = t;

        readSensors(t, dt);

        boolean aEdge = gamepad1.a && !prevA; prevA = gamepad1.a;
        boolean xEdge = gamepad1.x && !prevX; prevX = gamepad1.x;
        boolean estopDown = gamepad1.b || gamepad1.y;
        boolean estopEdge = estopDown && !prevEstop; prevEstop = estopDown;

        if (estopEdge && stage != Stage.IDLE && stage != Stage.DONE && stage != Stage.ABORTED) {
            abort((stage == Stage.FAULT_TEST || (stage == Stage.CENTER && nextAfterCenter == Stage.FAULT_TEST)) && savedOk
                    ? "FaultTest E-STOP by driver (B/Y) - healthy JSON already saved"
                    : "E-STOP pressed by driver (B/Y)");
            showTelemetry();
            return;
        }

        if (stage != Stage.IDLE && stage != Stage.DONE && stage != Stage.ABORTED
                && Math.abs(angleDeg) > HARD_ABORT_BOUND) {
            abort(String.format(Locale.US, "Safety abort: angle %.1f deg exceeded +-%.0f deg",
                    angleDeg, HARD_ABORT_BOUND));
            showTelemetry();
            return;
        }

        switch (stage) {
            case IDLE:
                if (actuatorCommanded) writePower(0.0);
                if (aEdge) startFullTunar(t);
                break;
            case DONE:
                if (actuatorCommanded) writePower(0.0);
                if (aEdge) startFullTunar(t);
                else if (xEdge && savedConfig != null) startFaultTest(t);
                break;
            case ABORTED:
                if (actuatorCommanded) writePower(0.0);
                if (aEdge) startFullTunar(t);
                else if (xEdge && savedConfig != null && savedOk) startFaultTest(t);
                break;
            case CENTER:     stepCenter(t); break;
            case BREAKOUT:   stepBreakout(t); break;
            case FF_SWEEP:   stepFfSweep(t); break;
            case STEP_ID:    stepStepId(t, dt); break;
            case VALIDATE:   stepValidate(t, dt); break;
            case FAULT_TEST: stepFaultTest(t, dt); break;
        }

        showTelemetry();
    }

    @Override
    public void stop() {
        if (actuatorCommanded) {
            writePower(0.0, true);
        }
    }

    // ==================== Hardware Binding & Sensing ====================

    private void bindActuator() {
        servo1 = null;
        servo2 = null;
        driveMotor = null;
        if (ACTUATOR_TYPE == FsaTurretCore.ActuatorType.DC_MOTOR) {
            if (hardwareMap.dcMotor.contains(MOTOR_NAME)) {
                driveMotor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
                driveMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                driveMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                driveMotor.setDirection(MOTOR_REVERSE
                        ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            }
        } else {
            if (hardwareMap.crservo.contains(SERVO_1_NAME)) {
                servo1 = hardwareMap.get(CRServo.class, SERVO_1_NAME);
                servo1.setDirection(SERVO_1_REVERSE
                        ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            }
            if (SERVO_2_NAME != null && !SERVO_2_NAME.trim().isEmpty()
                    && hardwareMap.crservo.contains(SERVO_2_NAME.trim())) {
                servo2 = hardwareMap.get(CRServo.class, SERVO_2_NAME.trim());
                servo2.setDirection(SERVO_2_REVERSE
                        ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            }
        }
    }

    /** Prefers Control Hub and skips Servo Hub to avoid 250 ms Lynx GetADC stalls. */
    private VoltageSensor selectVoltageSensor() {
        VoltageSensor fallback = null;
        for (Map.Entry<String, VoltageSensor> e : hardwareMap.voltageSensor.entrySet()) {
            String name = e.getKey();
            if (name != null && name.contains("Servo Hub")) continue;
            if (name != null && name.contains("Control Hub")) return e.getValue();
            if (fallback == null) fallback = e.getValue();
        }
        return fallback;
    }

    private void readSensors(double t, double dt) {
        int ticks = encoder.getCurrentPosition() - zeroTicks;
        double rawDeg = (ENCODER_REVERSE ? -ticks : ticks) / TICKS_PER_DEG;
        if (dt > 1e-4 && dt < 0.25) {
            rawOmegaDegS = (rawDeg - prevAngleDeg) / dt;
            double alpha = dt / (0.018 + dt);
            omegaDegS += alpha * (rawOmegaDegS - omegaDegS);
        }
        prevAngleDeg = rawDeg;
        angleDeg = rawDeg;

        if (voltageSensor != null && (t - lastVoltagePollT) >= 0.050) {
            double v = voltageSensor.getVoltage();
            if (Double.isFinite(v) && v > 1.0) {
                batteryV = Range.clip(v, MIN_VOLTAGE, MAX_VOLTAGE);
            }
            lastVoltagePollT = t;
        }
    }

    private double vScale() {
        return (ACTUATOR_TYPE == FsaTurretCore.ActuatorType.DC_MOTOR)
                ? (NOMINAL_VOLTAGE / Range.clip(batteryV, MIN_VOLTAGE, MAX_VOLTAGE))
                : 1.0;
    }

    private void writePowerU12(double u12) {
        writePower(u12 * vScale(), false);
    }

    private void writePower(double power) {
        writePower(power, false);
    }

    private void writePower(double power, boolean force) {
        double p = Range.clip(Double.isFinite(power) ? power : 0.0, -1.0, 1.0);
        currentCmdPower = p;
        if (!force && actuatorCommanded && !Double.isNaN(lastWrittenPower)
                && Math.abs(p - lastWrittenPower) < WRITE_DEADBAND) {
            return;
        }
        lastWrittenPower = p;
        actuatorCommanded = true;
        if (servo1 != null) servo1.setPower(p);
        if (servo2 != null) servo2.setPower(p);
        if (driveMotor != null) driveMotor.setPower(p);
    }

    private double currentU12() {
        return currentCmdPower / vScale();
    }

    // ==================== Pipeline Entry & Auto-Center ====================

    private void startFullTunar(double t) {
        if (ACTUATOR_TYPE == FsaTurretCore.ActuatorType.DC_MOTOR && driveMotor == null) {
            abort("DC motor '" + MOTOR_NAME + "' not found in hardwareMap");
            return;
        }
        if (ACTUATOR_TYPE == FsaTurretCore.ActuatorType.CR_SERVO && servo1 == null) {
            abort("CR servo '" + SERVO_1_NAME + "' not found in hardwareMap");
            return;
        }
        if (SAFE_SWEEP_BOUND < 45.0 || HARD_ABORT_BOUND <= SAFE_SWEEP_BOUND) {
            abort("Invalid safety bounds: require 45 <= SAFE_SWEEP_BOUND < HARD_ABORT_BOUND");
            return;
        }
        if (hood != null) {
            hood.setPosition(Range.clip(HOOD_CLEARANCE_POS, 0.0, 1.0));
        }
        sweepPosU.clear(); sweepPosW.clear();
        sweepNegU.clear(); sweepNegW.clear();
        stepSamples.clear();
        valConfigs.clear();
        fittedModel = new TurretFfModel();
        winningConfig = null;
        saveStatus = "";

        dirSign = 1;
        probeU = 0.02;
        startCenter(t, 0.0, Stage.BREAKOUT, "centering before breakout (+)");
    }

    private double sweepStartPos(int dir) {
        return -dir * Math.min(95.0, SAFE_SWEEP_BOUND * 0.68);
    }

    private void startCenter(double t, double targetDeg, Stage next, String desc) {
        centerTargetDeg = Range.clip(targetDeg, -SAFE_SWEEP_BOUND + 20.0, SAFE_SWEEP_BOUND - 20.0);
        nextAfterCenter = next;
        enter(Stage.CENTER, t, desc);
    }

    private void stepCenter(double t) {
        double err = centerTargetDeg - angleDeg;
        if (Math.abs(err) <= 4.0 && Math.abs(omegaDegS) < 20.0) {
            writePower(0.0);
            if (t - tPhase >= 0.25) {
                transitionAfterCenter(t);
            }
            return;
        }
        tPhase = t;
        if (t - tStage > 5.0) {
            abort(String.format(Locale.US, "Auto-center timeout at %.1f deg (target %.1f)",
                    angleDeg, centerTargetDeg));
            return;
        }
        double uMag = Range.clip(0.08 + 0.005 * Math.abs(err), 0.08, 0.30);
        writePowerU12(Math.copySign(uMag, err));
    }

    private void transitionAfterCenter(double t) {
        switch (nextAfterCenter) {
            case BREAKOUT:   beginBreakoutProbe(t); break;
            case FF_SWEEP:   beginFfSweepPoint(t); break;
            case STEP_ID:    beginStepId(t); break;
            case VALIDATE:   startValCandidate(t); break;
            case FAULT_TEST: beginFaultSubPhase(t); break;
            default:
                writePower(0.0);
                enter(Stage.IDLE, t, "ready");
                break;
        }
    }

    // ==================== Stage 1: BREAKOUT (+ and -) ====================

    private void beginBreakoutProbe(double t) {
        probeHoldStart = t;
        probeOmegaBuf.clear();
        enter(Stage.BREAKOUT, t, String.format(Locale.US, "breakout (%s) u=%.2f",
                dirSign > 0 ? "+" : "-", probeU));
        writePowerU12(dirSign * probeU);
    }

    private void stepBreakout(double t) {
        if ((dirSign > 0 && angleDeg >= SAFE_SWEEP_BOUND - 10.0)
                || (dirSign < 0 && angleDeg <= -SAFE_SWEEP_BOUND + 10.0)) {
            writePower(0.0);
            startCenter(t, -dirSign * Math.min(60.0, SAFE_SWEEP_BOUND * 0.45),
                    Stage.BREAKOUT, "re-centering for breakout");
            return;
        }
        double el = t - probeHoldStart;
        if (el >= 0.25) {
            probeOmegaBuf.add(dirSign * rawOmegaDegS);
        }
        if (el < 0.45) return;

        double meanW = mean(probeOmegaBuf);
        if (meanW > TurretFfModel.MOVE_DETECT_DEG_S) {
            writePower(0.0);
            if (dirSign > 0) {
                breakoutPosU = probeU;
                minMovePosW = meanW;
                dirSign = -1;
                probeU = 0.02;
                startCenter(t, 0.0, Stage.BREAKOUT, "centering for breakout (-)");
            } else {
                breakoutNegU = probeU;
                minMoveNegW = meanW;
                dirSign = 1;
                sweepIdx = 0;
                startCenter(t, sweepStartPos(1), Stage.FF_SWEEP, "positioning for FF sweep (+)");
            }
            return;
        }

        probeU += 0.01;
        if (probeU > 0.45) {
            abort("Turret did not move up to u=0.45 -> check wiring/encoder/direction");
            return;
        }
        probeHoldStart = t;
        probeOmegaBuf.clear();
        stageDesc = String.format(Locale.US, "breakout (%s) u=%.2f",
                dirSign > 0 ? "+" : "-", probeU);
        writePowerU12(dirSign * probeU);
    }

    // ==================== Stage 2: FF_SWEEP (+ and -) ====================

    private void beginFfSweepPoint(double t) {
        double uBreak = (dirSign > 0) ? breakoutPosU : breakoutNegU;
        double uCmd = Range.clip(uBreak + SWEEP_FRACS[sweepIdx] * (0.95 - uBreak), uBreak, 0.95);
        sweepStepStart = t;
        steadyWBuf.clear();
        steadyUBuf.clear();
        enter(Stage.FF_SWEEP, t, String.format(Locale.US, "sweep (%s) %d/%d u=%.2f",
                dirSign > 0 ? "+" : "-", sweepIdx + 1, SWEEP_FRACS.length, uCmd));
        writePowerU12(dirSign * uCmd);
    }

    private void stepFfSweep(double t) {
        double el = t - sweepStepStart;
        boolean nearEdge = (dirSign > 0 && angleDeg >= SAFE_SWEEP_BOUND - 18.0)
                || (dirSign < 0 && angleDeg <= -SAFE_SWEEP_BOUND + 18.0);

        if (el >= 0.22) {
            steadyWBuf.add(dirSign * rawOmegaDegS);
            steadyUBuf.add(Math.abs(currentU12()));
        }

        if (el < 0.55 && !nearEdge) return;

        writePower(0.0);
        if (steadyWBuf.size() >= 4) {
            double avgW = Math.max(0.0, mean(steadyWBuf));
            double avgU = mean(steadyUBuf);
            if (dirSign > 0) {
                sweepPosU.add(avgU);
                sweepPosW.add(avgW);
            } else {
                sweepNegU.add(avgU);
                sweepNegW.add(avgW);
            }
        }

        sweepIdx++;
        if (sweepIdx < SWEEP_FRACS.length) {
            startCenter(t, sweepStartPos(dirSign), Stage.FF_SWEEP,
                    String.format(Locale.US, "re-centering for sweep (%s) %d/%d",
                            dirSign > 0 ? "+" : "-", sweepIdx + 1, SWEEP_FRACS.length));
        } else if (dirSign > 0) {
            dirSign = -1;
            sweepIdx = 0;
            startCenter(t, sweepStartPos(-1), Stage.FF_SWEEP, "positioning for FF sweep (-)");
        } else {
            finishFfFit(t);
        }
    }

    private void finishFfFit(double t) {
        TurretFfModel.DirModel fitPos = TurretFfModel.fitDirection(toArray(sweepPosU), toArray(sweepPosW));
        TurretFfModel.DirModel fitNeg = TurretFfModel.fitDirection(toArray(sweepNegU), toArray(sweepNegW));
        TurretFfModel.copyDir(fitPos, fittedModel.pos);
        TurretFfModel.copyDir(fitNeg, fittedModel.neg);
        fittedModel.pos.uBreakout = breakoutPosU;
        if (fittedModel.pos.omegaMinMoveDegS <= TurretFfModel.MOVE_DETECT_DEG_S) {
            fittedModel.pos.omegaMinMoveDegS = minMovePosW;
        }
        fittedModel.neg.uBreakout = breakoutNegU;
        if (fittedModel.neg.omegaMinMoveDegS <= TurretFfModel.MOVE_DETECT_DEG_S) {
            fittedModel.neg.omegaMinMoveDegS = minMoveNegW;
        }

        stepPowerU = Range.clip(Math.max(breakoutPosU + 0.25, 0.50), 0.35, 0.75);
        startCenter(t, sweepStartPos(1), Stage.STEP_ID, "positioning for step ID (tau & L)");
    }

    // ==================== Stage 3: STEP_ID (tau & L) ====================

    private void beginStepId(double t) {
        stepSamples.clear();
        enter(Stage.STEP_ID, t, String.format(Locale.US, "step ID u=%.2f", stepPowerU));
        writePowerU12(stepPowerU);
    }

    private void stepStepId(double t, double dt) {
        double el = t - tStage;
        if (dt > 1e-4 && dt < 0.25) {
            stepSamples.add(new double[]{el, rawOmegaDegS});
        }
        if (el >= 0.45 || angleDeg >= SAFE_SWEEP_BOUND - 15.0) {
            writePower(0.0);
            fitTauAndDeadTime();
            buildValidationCandidates();
            startCenter(t, 0.0, Stage.VALIDATE, "centering for validation steps");
        }
    }

    private void fitTauAndDeadTime() {
        if (stepSamples.size() < 8) {
            identifiedTauSec = 0.045;
            identifiedDeadTimeSec = 0.040;
            return;
        }
        double tEnd = stepSamples.get(stepSamples.size() - 1)[0];
        double plateauStart = 0.65 * tEnd;
        double tailSum = 0.0;
        int tailCnt = 0;
        for (double[] s : stepSamples) {
            if (s[0] >= plateauStart) {
                tailSum += s[1];
                tailCnt++;
            }
        }
        if (tailCnt < 3) {
            tailSum = 0.0;
            tailCnt = 0;
            int from = Math.max(0, stepSamples.size() - 6);
            for (int i = from; i < stepSamples.size(); i++) {
                tailSum += stepSamples.get(i)[1];
                tailCnt++;
            }
        }
        double wSteady = tailSum / Math.max(1, tailCnt);
        if (!Double.isFinite(wSteady) || wSteady < 20.0) {
            wSteady = Math.max(25.0, fittedModel.steadySpeedForPower(stepPowerU, 0.0));
        }

        double bestSse = Double.POSITIVE_INFINITY;
        double bestL = 0.040;
        double bestTau = 0.045;

        for (int i = 0; i <= 23; i++) {
            double L = 0.005 + i * 0.005;
            for (int j = 0; j <= 24; j++) {
                double tau = 0.015 * Math.pow(0.200 / 0.015, j / 24.0);
                double sse = stepModelSse(wSteady, L, tau);
                if (sse < bestSse) { bestSse = sse; bestL = L; bestTau = tau; }
            }
        }
        double lLo = Math.max(0.005, bestL - 0.008), lHi = Math.min(0.130, bestL + 0.008);
        double tLo = Math.max(0.012, bestTau * 0.72), tHi = Math.min(0.220, bestTau * 1.38);
        for (int i = 0; i <= 12; i++) {
            double L = lLo + (lHi - lLo) * i / 12.0;
            for (int j = 0; j <= 16; j++) {
                double tau = tLo * Math.pow(tHi / tLo, j / 16.0);
                double sse = stepModelSse(wSteady, L, tau);
                if (sse < bestSse) { bestSse = sse; bestL = L; bestTau = tau; }
            }
        }
        identifiedDeadTimeSec = Range.clip(bestL, 0.005, 0.130);
        identifiedTauSec = Range.clip(bestTau, 0.015, 0.220);
    }

    private double stepModelSse(double wSteady, double L, double tau) {
        double sse = 0.0;
        for (double[] s : stepSamples) {
            double t = s[0];
            double pred = (t <= L) ? 0.0 : wSteady * (1.0 - Math.exp(-(t - L) / tau));
            double err = s[1] - pred;
            sse += err * err;
        }
        return sse;
    }

    // ==================== Stage 4: VALIDATE ====================

    private void buildValidationCandidates() {
        valConfigs.clear();
        for (double frac : BRAKE_SOFTNESS) {
            FsaTurretCore.Config c = FsaTurretCore.synthesizeConfig(
                    ACTUATOR_TYPE, fittedModel, identifiedTauSec, identifiedDeadTimeSec, frac);
            c.minAngleDeg = MIN_ANGLE_DEG;
            c.maxAngleDeg = MAX_ANGLE_DEG;
            c.faultConfirmSec = FAULT_CONFIRM_SEC;
            c.faultClearSec = FAULT_CLEAR_SEC;
            c.faultDobFrac = FAULT_DOB_FRAC;
            valConfigs.add(c);
        }
        valCandIdx = 0;
        valLegIdx = 0;
    }

    private void startValCandidate(double t) {
        valCore = new FsaTurretCore(valConfigs.get(valCandIdx));
        valLegIdx = 0;
        valLegScoreSum = 0.0;
        startValLeg(t);
    }

    private void startValLeg(double t) {
        double step = Math.min(VAL_STEP_DEG, SAFE_SWEEP_BOUND * 0.55);
        double[] legs = {step, 0.0, -step, 0.0};
        valTargetDeg = legs[valLegIdx];
        valStartDeg = angleDeg;
        valLegStartT = t;
        valPeakOvershoot = 0.0;
        valSettleSec = 1.6;
        valSettledSince = Double.NaN;
        valPrevU = currentCmdPower;
        valTvU = 0.0;
        enter(Stage.VALIDATE, t, String.format(Locale.US, "val %d/%d (soft=%.2f) leg %d/4 -> %.0f",
                valCandIdx + 1, BRAKE_SOFTNESS.length, BRAKE_SOFTNESS[valCandIdx],
                valLegIdx + 1, legs.length, valTargetDeg));
    }

    private void stepValidate(double t, double dt) {
        double uMotor = valCore.update(dt, angleDeg, omegaDegS, valTargetDeg, 0.0, batteryV, 0.0);
        writePower(uMotor);

        double el = t - valLegStartT;
        double moveSign = Math.signum(valTargetDeg - valStartDeg);
        if (Math.abs(moveSign) > 0.5) {
            double overshoot = (angleDeg - valTargetDeg) * moveSign;
            if (overshoot > valPeakOvershoot) valPeakOvershoot = overshoot;
        }
        valTvU += Math.abs(uMotor - valPrevU);
        valPrevU = uMotor;

        double tol = Math.max(1.5, valConfigs.get(valCandIdx).onTargetTolDeg);
        if (Math.abs(valTargetDeg - angleDeg) <= tol && Math.abs(omegaDegS) <= 25.0) {
            if (Double.isNaN(valSettledSince)) valSettledSince = t;
            if (valSettleSec >= 1.59 && (t - valSettledSince) >= 0.12) {
                valSettleSec = valSettledSince - valLegStartT;
            }
        } else {
            valSettledSince = Double.NaN;
            valSettleSec = 1.6;
        }

        if (el < 1.35) return;

        double finalErr = Math.abs(valTargetDeg - angleDeg);
        double overPen = 0.8 * valPeakOvershoot + 2.5 * Math.pow(Math.max(0.0, valPeakOvershoot - 1.5), 2);
        double tvRate = valTvU / Math.max(0.2, el);
        double legScore = 4.0 * valSettleSec + overPen + 0.6 * finalErr + 0.25 * tvRate;
        valLegScoreSum += legScore;

        valLegIdx++;
        if (valLegIdx < 4) {
            startValLeg(t);
            return;
        }
        valScores[valCandIdx] = valLegScoreSum / 4.0;
        valCandIdx++;
        if (valCandIdx < valConfigs.size()) {
            writePower(0.0);
            startCenter(t, 0.0, Stage.VALIDATE,
                    String.format(Locale.US, "re-centering before val %d/%d",
                            valCandIdx + 1, valConfigs.size()));
        } else {
            finishAndSave(t);
        }
    }

    private void finishAndSave(double t) {
        writePower(0.0, true);
        int bestIdx = 0;
        for (int i = 1; i < valConfigs.size(); i++) {
            if (valScores[i] < valScores[bestIdx]) bestIdx = i;
        }
        winningConfig = valConfigs.get(bestIdx);
        winningConfig.minAngleDeg = MIN_ANGLE_DEG;
        winningConfig.maxAngleDeg = MAX_ANGLE_DEG;
        winningSoftness = BRAKE_SOFTNESS[bestIdx];
        savedConfig = winningConfig.copy();
        savedOk = savedConfig.saveToFile(OUTPUT_JSON_PATH);
        saveStatus = (savedOk ? "SAVED -> " : "SAVE FAIL -> ") + OUTPUT_JSON_PATH;
        startFaultTest(t);
    }

    // ==================== Stage 5: FAULT_TEST (In-Memory Sabotaged FF) ====================

    private static void sabotageDirFf(TurretFfModel.DirModel d) {
        d.kS *= 0.55;
        d.kV *= 0.60;
        d.a *= 0.60;
        d.uBreakout *= 0.55;
    }

    private void startFaultTest(double t) {
        if (savedConfig == null) {
            enter(Stage.DONE, t, "complete");
            return;
        }
        if (hood != null) {
            hood.setPosition(Range.clip(HOOD_CLEARANCE_POS, 0.0, 1.0));
        }
        // Build sabotaged in-memory copy ONLY; saved healthy JSON on disk is never modified
        faultBadCfg = savedConfig.copy();
        faultBadCfg.minAngleDeg = -SAFE_SWEEP_BOUND;
        faultBadCfg.maxAngleDeg = SAFE_SWEEP_BOUND;
        faultBadCfg.faultConfirmSec = FAULT_CONFIRM_SEC;
        faultBadCfg.faultClearSec = FAULT_CLEAR_SEC;
        faultBadCfg.faultDobFrac = FAULT_DOB_FRAC;
        sabotageDirFf(faultBadCfg.ffModel.pos);
        sabotageDirFf(faultBadCfg.ffModel.neg);

        faultSubPhase = 0;
        faultLegIdx = 0;
        dobSettleSec = Double.NaN;
        dobFinalErrDeg = Double.NaN;
        dobMaxOverDeg = 0.0;
        dobPeakDHat = 0.0;
        dobFaultAlertFired = false;
        pidfSettleSec = Double.NaN;
        pidfFinalErrDeg = Double.NaN;
        pidfMaxOverDeg = 0.0;
        faultTestDone = false;

        startCenter(t, 0.0, Stage.FAULT_TEST, "centering for fault test (Cascade+DOB)");
    }

    private void beginFaultSubPhase(double t) {
        faultCore = new FsaTurretCore(faultBadCfg.copy());
        faultCore.setSimplePidfMode(faultSubPhase == 1);
        faultCore.reset(angleDeg);
        faultLegIdx = 0;
        faultSubSettleSum = 0.0;
        faultTailErrSum = 0.0;
        faultTailErrCnt = 0;
        beginFaultLeg(t);
    }

    private void beginFaultLeg(double t) {
        double faultStep = Math.min(45.0, SAFE_SWEEP_BOUND * 0.45);
        faultTargetDeg = (faultLegIdx == 0) ? faultStep : 0.0;
        faultStartDeg = angleDeg;
        faultLegStartT = t;
        faultLegSettleSec = 2.2;
        faultLegSettledSince = Double.NaN;
        faultLegPeakOver = 0.0;
        String modeLabel = (faultSubPhase == 0) ? "1/2 Cascade+DOB" : "2/2 Simple Pos PIDF";
        enter(Stage.FAULT_TEST, t, String.format(Locale.US, "%s leg %d/2 -> %.0f deg",
                modeLabel, faultLegIdx + 1, faultTargetDeg));
    }

    private void stepFaultTest(double t, double dt) {
        double uMotor = faultCore.update(dt, angleDeg, omegaDegS, faultTargetDeg, 0.0, batteryV, 0.0);
        writePower(uMotor);

        double el = t - faultLegStartT;
        double moveSign = Math.signum(faultTargetDeg - faultStartDeg);
        if (Math.abs(moveSign) > 0.5) {
            double overshoot = (angleDeg - faultTargetDeg) * moveSign;
            if (overshoot > faultLegPeakOver) faultLegPeakOver = overshoot;
        }
        if (faultSubPhase == 0) {
            double dAbs = Math.abs(faultCore.dHat());
            if (dAbs > dobPeakDHat) dobPeakDHat = dAbs;
            if (faultCore.isFaultAlertActive()) dobFaultAlertFired = true;
        }

        double tol = Math.max(2.0, Math.max(faultBadCfg.onTargetTolDeg, faultBadCfg.stopBandDeg * 1.45));
        double absErr = Math.abs(faultTargetDeg - angleDeg);
        if (absErr <= tol && Math.abs(omegaDegS) <= 25.0) {
            if (Double.isNaN(faultLegSettledSince)) faultLegSettledSince = t;
            if (faultLegSettleSec >= 2.19 && (t - faultLegSettledSince) >= 0.12) {
                faultLegSettleSec = faultLegSettledSince - faultLegStartT;
            }
        } else {
            faultLegSettledSince = Double.NaN;
            faultLegSettleSec = 2.2;
        }

        if (el >= 1.80) {
            faultTailErrSum += absErr;
            faultTailErrCnt++;
        }

        if (el < 2.20) return;

        faultSubSettleSum += faultLegSettleSec;
        if (faultSubPhase == 0) {
            if (faultLegPeakOver > dobMaxOverDeg) dobMaxOverDeg = faultLegPeakOver;
        } else {
            if (faultLegPeakOver > pidfMaxOverDeg) pidfMaxOverDeg = faultLegPeakOver;
        }

        faultLegIdx++;
        if (faultLegIdx < 2) {
            beginFaultLeg(t);
            return;
        }

        double avgSettle = faultSubSettleSum / 2.0;
        double tailErr = faultTailErrCnt > 0 ? (faultTailErrSum / faultTailErrCnt) : absErr;
        if (faultSubPhase == 0) {
            dobSettleSec = avgSettle;
            dobFinalErrDeg = tailErr;
            faultSubPhase = 1;
            writePower(0.0);
            startCenter(t, 0.0, Stage.FAULT_TEST, "centering for fault test (Simple Pos PIDF)");
        } else {
            pidfSettleSec = avgSettle;
            pidfFinalErrDeg = tailErr;
            faultTestDone = true;
            writePower(0.0, true);
            enter(Stage.DONE, t, "complete");
        }
    }

    // ==================== Driver Station Telemetry ====================

    private void showTelemetry() {
        if (stage == Stage.DONE && winningConfig != null) {
            telemetry.addData("Status", String.format(Locale.US, "DONE | %s | soft=%.2f (aBrake=%.0f)",
                    ACTUATOR_TYPE.name(), winningSoftness, winningConfig.aBrakeDegS2));
            telemetry.addData("FF+", String.format(Locale.US, "%s uB=%.2f wMin=%.1f wMax=%.0f R2=%.3f",
                    winningConfig.ffModel.pos.modelType.name(), winningConfig.ffModel.pos.uBreakout,
                    winningConfig.ffModel.pos.omegaMinMoveDegS, winningConfig.ffModel.pos.omegaMaxDegS,
                    winningConfig.ffModel.pos.r2));
            telemetry.addData("FF-", String.format(Locale.US, "%s uB=%.2f wMin=%.1f wMax=%.0f R2=%.3f",
                    winningConfig.ffModel.neg.modelType.name(), winningConfig.ffModel.neg.uBreakout,
                    winningConfig.ffModel.neg.omegaMinMoveDegS, winningConfig.ffModel.neg.omegaMaxDegS,
                    winningConfig.ffModel.neg.r2));
            telemetry.addData("Plant", String.format(Locale.US,
                    "tau=%.0fms L=%.0fms kPPos=%.1f kPVel=%.4f | scores %.2f/%.2f/%.2f",
                    winningConfig.tauSec * 1000.0, winningConfig.deadTimeSec * 1000.0,
                    winningConfig.kPPos, winningConfig.kPVel,
                    valScores[0], valScores[1], valScores[2]));
            telemetry.addData("JSON", saveStatus);
            if (faultTestDone) {
                telemetry.addData("FaultTest", String.format(Locale.US,
                        "%s | FaultTest DOB: err=%.1fd set=%.1fs ov=%.1fd dHat=%.2f flt=%s | PIDF: err=%.1fd set=%.1fs ov=%.1fd | X=retest faults",
                        savedOk ? "Saved OK" : "SAVE FAIL",
                        dobFinalErrDeg, dobSettleSec, dobMaxOverDeg, dobPeakDHat, dobFaultAlertFired ? "Y" : "N",
                        pidfFinalErrDeg, pidfSettleSec, pidfMaxOverDeg));
            }
            telemetry.addData("Action", "Press X to retest faults, or A for full rerun");
            telemetry.update();
            return;
        }
        if (stage == Stage.ABORTED) {
            telemetry.addData("Status", "ABORTED");
            telemetry.addData("Reason", abortReason);
            if (savedOk) {
                telemetry.addData("JSON", saveStatus);
            }
            telemetry.addData("Live", String.format(Locale.US, "ang=%.1f deg vel=%.0f deg/s V=%.1f",
                    angleDeg, omegaDegS, batteryV));
            telemetry.addData("Action", savedOk
                    ? "Healthy JSON kept. Press X to retest faults, or A for full retry"
                    : "Fix issue, re-center turret, then press A to retry");
            telemetry.update();
            return;
        }
        telemetry.addData("Stage", stage.name() + " - " + stageDesc);
        telemetry.addData("Live", String.format(Locale.US, "ang=%.1f deg vel=%.0f deg/s pwr=%.2f V=%.1f",
                angleDeg, omegaDegS, currentCmdPower, batteryV));
        telemetry.addData("Action", stage == Stage.IDLE
                ? String.format(Locale.US, "Align FRONT (0 deg), press A to arm & start (bounds +-%.0f deg)", SAFE_SWEEP_BOUND)
                : String.format(Locale.US, "Running inside +-%.0f deg... Press B or Y for instant E-STOP", SAFE_SWEEP_BOUND));
        telemetry.update();
    }

    // ==================== Utilities ====================

    private void enter(Stage s, double t, String desc) {
        stage = s;
        tStage = t;
        tPhase = t;
        stageDesc = desc;
    }

    private void abort(String reason) {
        if (actuatorCommanded) writePower(0.0, true);
        stage = Stage.ABORTED;
        abortReason = reason;
    }

    private static double mean(List<Double> vals) {
        if (vals.isEmpty()) return 0.0;
        double sum = 0.0;
        for (double v : vals) sum += v;
        return sum / vals.size();
    }

    private static double[] toArray(List<Double> vals) {
        double[] arr = new double[vals.size()];
        for (int i = 0; i < vals.size(); i++) arr[i] = vals.get(i);
        return arr;
    }
}
