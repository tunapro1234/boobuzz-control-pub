/*
 * ============================================================================
 * REFERENCE CODE ONLY — NOT A STANDALONE DROP-IN LIBRARY (FTC #25577 ZAGANOS)
 * ============================================================================
 * This file is a reference snapshot from Team #25577's CR-servo turret.
 * It depends on team-specific classes that you must stub, replace, or delete:
 *   - com.bylazar.configurables.annotations.Configurable (Panels annotation)
 *   - org.firstinspires.ftc.teamcode.config.{RobotConstants, CodeOnly, Doc}
 *   - org.firstinspires.ftc.teamcode.subsystems.TurretSwitch
 *
 * SAFETY WARNING — MECHANICAL STOPS & CABLE PROTECTION:
 *   Before powering ANY turret, set minDeg / maxDeg (from RobotConstants) to
 *   match YOUR robot's physical soft stops and cable wrap clearance. Never
 *   reuse ZAGANOS's CR-servo constants (kS, FF tables, limits) on another robot.
 *   If your turret uses a geared DC/brushless motor, do NOT use this CR-servo
 *   stiction/rational-FF architecture — use standard DC velocity/position control.
 * ============================================================================
 */
package org.firstinspires.ftc.teamcode.subsystems.simple;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.CodeOnly;
import org.firstinspires.ftc.teamcode.config.Doc;
import org.firstinspires.ftc.teamcode.subsystems.TurretSwitch;

import java.util.Locale;

/**
 * The match turret (the only one since 13 Dec; on the robot since 11 Dec). Two CR servos (turret1, turret2) on one gear +
 * REV Through Bore on a motor port's encoder input + magnetic switch (TurretSwitch, read only). Angle: 0 = robot front,
 * + = left. Window minDeg..maxDeg (cables).
 *
 * INIT: the turret never moves; update() writes 0 until onStart() (rule G304.H).
 *
 * ZERO: by hand at INIT only (turret at the robot front, or against a stop with initAt STOP). No homing and, since
 * 13 Dec, no switch correction: the switch is only read (screen, run file sw_on/sw_off).
 * Warning only: an ON edge read more than ZERO_SUSPECT_DEG from its calibrated angle (TurretSwitch.UP_ON_DEG / DOWN_ON_DEG by
 * direction) sets zeroSuspectDeg() (TeleOp '!!' line, run file zero_suspect); the zero is never touched.
 *
 * Every update() picks ONE way to make the power; it is mode() and goes to the run file (turret_mode) and the TARET line:
 *   OFF     no power: INIT, stop(), or initAt STOP without a measured stopDeg (zero unknown)
 *   SKIP    no power this loop: first loop after a zero change, or a loop longer than 0.2 s (speed unknown)
 *   MANUAL  setManualPower
 *   STALL   stall guard cut: 1 s rest, or latched (see the stall guard below)
 *   HOLD    still target inside the settling deadband (and slow): power 0 (cable chain removed, holds without clicking)
 *   LIMIT   the chosen power pushed out of the window at the window end: cut to 0
 *   CASCADE single-pipeline Cascade + Continuous Profile + Velocity FF controller
 *   (COAST, TRACK, WAIT, PID are kept in the Mode enum only for RunFile ordinal backward compatibility and are unused.)
 *
 * Controller (control()): single pipeline, no mode hacks:
 *   1. Settling deadband: still target (|fv| <= TARGET_MOVE_VEL), |e| <= holdEnterFrac * tol() (exit above holdExitFrac * tol()), |v| < REST_VEL -> power 0 (HOLD).
 *      A/B options (default off = today): approachVMinDegS + coastCut, slowTargetWaitVMin, reverseBrakeMax, brakeFfCut;
 *      TEST 2 - Turret tunar stage AB measures each against today on the robot.
 *   2. Outer loop (Position -> Desired Velocity v_cmd):
 *      - Dead-time-aware braking curve: vBrake = -aDecel * td + sqrt((aDecel * td)^2 + 2 * aDecel * |e|), td = max(0, deadTimeSec).
 *      - Linear near target smoothly capped by braking curve and max speed:
 *        vApproach = sign(e) * min(maxVelDegS, posKP * |e|, vBrake).
 *      - Add target velocity (turret frame, from Robot.turretTurnFF or target differencing):
 *        vRaw = clip(fv + vApproach, -maxVelDegS, maxVelDegS).
 *      - Gear-safe acceleration slew limit (accelDegS2): ramps profileVel toward vRaw at accelDegS2 * dt when accelerating
 *        away from 0 or reversing, while allowing immediate decrease when braking toward 0 (braking is never delayed).
 *   3. Inner loop (v_cmd -> Servo Power):
 *      - Directional velocity FF table (ffSpeeds / ffPowersPos / ffPowersNeg), linearly extrapolated above the last row
 *        up to maxPower.
 *      - Conservative velocity P feedback: out = clip(ff + velKP * (v_cmd - velocity), -maxPower, maxPower).
 *        Pure FF (velKP = 0) also works cleanly.
 *
 * Stall guard (cable snag, jam, dead encoder, wrong zero on a stop): pushing harder than kS + 0.05 with v < 5 deg/s for 0.4 s
 * cuts power for 1 s, then it retries. A second cut less than 1 degree from the first = not turning: power stays OFF
 * (LATCHED) until the angle moves 3 degrees, a new target >= TARGET_RESET_DEG away (one 0.4 s retry; at most 2 until it
 * turns again), gamepad 2 back (home()), manual power, stop() or zeroHere().
 */
@Configurable
public class Turret {
    /** When the zero is taken (if a zero came from auto, both use it). */
    public enum ZeroAt { INIT, START }

    /** Where the turret is at INIT: FRONT (robot front, angle 0) or STOP (pushed against the stop, angle stopDeg). */
    public enum InitAt { FRONT, STOP }

    /** Magnetic switch: OFF (not read) or WATCH (read for the screen and the run file). The switch never changes the angle. */
    public enum SwitchMode { OFF, WATCH }

    /** Velocity feedforward model: directional lookup table (TABLE) or smooth saturation curve (RATIONAL). */
    public enum FfModel { TABLE, RATIONAL }

    /**
     * Position controller mode (live-switchable in Web UI / tunable.json or gamepad1 Y in TEST 2 live mode):
     *   SMITH_DOB : Smith Predictor (dead-time state predictor) + saturation-safe Disturbance Observer (default)
     *   SMITH     : Pure Smith Predictor (deterministic physics model, DOB off)
     *   CASCADE   : Classic Cascade + single coastCut baseline (no dead-time state predictor)
     */
    public enum ControlMode { SMITH_DOB, SMITH, CASCADE }

    /**
     * Where this loop's power came from (run file turret_mode = ordinal; keep the order, append new values at the end).
     * COAST, TRACK, WAIT, PID are legacy ordinals (unused by the cascade controller).
     */
    public enum Mode { OFF, SKIP, MANUAL, STALL, COAST, TRACK, WAIT, HOLD, PID, LIMIT, CASCADE }

    /** Which turret CR servo(s) receive power in MANUAL mode (diagnostics only; resets to BOTH on any other command). */
    public enum ServoMask { BOTH, SERVO1, SERVO2 }

    /** Magnetic switch homing state machine (continuous smooth velocity, bidirectional edge average). */
    public enum HomingState {
        IDLE, PREP, LEAVE, SEEK_POS, CLEAR_POS, REFINE_NEG, SEEK_NEG, CLEAR_NEG, REFINE_POS, DONE, FAILED
    }

    // ---- Magnetic switch homing constants (final -> never in tunable.json)
    public static final double HOME_VEL_DEG_S = 85.0;
    public static final double HOME_PREP_SEC = 0.30;
    public static final double HOME_PAUSE_SEC = 0.15;
    public static final double HOME_CLEAR_EXTRA_DEG = 10.0;
    public static final double HOME_CLEAR_MAX_DEG = 35.0;
    public static final double HOME_SEEK_POS_MAX_DEG = 380.0;
    public static final double HOME_SEEK_NEG_MAX_DEG = 380.0;
    public static final double HOME_REFINE_MAX_DEG = 45.0;
    public static final double HOME_STALL_GRACE_SEC = 0.30;
    public static final double HOME_STALL_SEC = 0.45;
    public static final double HOME_STALL_VEL_DEG_S = 5.0;
    public static final double HOME_TIMEOUT_SEC = 18.0;
    public static final double HOME_MAX_POWER = 0.35;
    public static final double HOME_MIN_EDGE_VEL_DEG_S = 3.0;
    public static final double HOME_HOOD_MIN_POS = 0.35;

    /**
     * Instance-only parameter overrides for TurretTunarCore (never mutates static settings).
     * Any NaN scalar or null enum/array falls back to the corresponding static setting.
     */
    public static final class TestParams {
        public double maxPower = Double.NaN;
        public double maxVelDegS = Double.NaN;
        public double satPower = Double.NaN;
        public double accelDegS2 = Double.NaN;
        public double decelDegS2 = Double.NaN;
        public double deadTimeSec = Double.NaN;
        public double posKP = Double.NaN;
        public double velKP = Double.NaN;
        public double velKI = Double.NaN;
        public double velKD = Double.NaN;
        public double toleranceDeg = Double.NaN;
        public double kSPos = Double.NaN;
        public double kSNeg = Double.NaN;
        public FfModel ffModel = null;
        public double[] ffSpeeds = null;
        public double[] ffSpeedsPos = null;
        public double[] ffSpeedsNeg = null;
        public double[] ffPowersPos = null;
        public double[] ffPowersNeg = null;
        public double ffMinVelPos = Double.NaN;
        public double ffSatVelPos = Double.NaN;
        public double ffRatKPos = Double.NaN;
        public double ffMinVelNeg = Double.NaN;
        public double ffSatVelNeg = Double.NaN;
        public double ffRatKNeg = Double.NaN;
        public double shooterFfScalePos = Double.NaN;
        public double shooterFfScaleNeg = Double.NaN;
        public double shooterVelKP = Double.NaN;
        public double shooterPosKP = Double.NaN;
        public double shooterDecelDegS2 = Double.NaN;
        // A/B options (TurretTunar AB stage). NaN = the static setting below (whose default = today's behaviour).
        public ControlMode controlMode = null;
        public double smithDelaySec = Double.NaN;
        public double smithTauAccSec = Double.NaN;
        public double smithTauBrakeSec = Double.NaN;
        public double smithDobGain = Double.NaN;
        public double approachVMinDegS = Double.NaN;
        public double coastCut = Double.NaN;          // > 0.5 = on
        public double coastSec = Double.NaN;
        public double slowTargetWaitVMin = Double.NaN;
        public double holdEnterFrac = Double.NaN;
        public double holdExitFrac = Double.NaN;
        public double reverseBrakeMax = Double.NaN;
        public double brakeFfCut = Double.NaN;        // > 0.5 = on (today)
    }

    // ---- Hardware (@CodeOnly: never in tunable.json)
    @Doc(value = "Taret enkoderinin takili oldugu motor portu (config adi). 0 ya da 3 numarali port olmali: m0 = CH motor 0, m3 = CH motor 3, feeder = EH motor 3. Sonraki INIT'te gecerli")
    @CodeOnly public static String encoderPort = "m3";
    @CodeOnly @Doc(value = "Taret derece basina enkoder tick. CAD: 8192*230/42/360 = 124,6. Olcum: tareti elle 90 derece cevir, tick farki/90", unit = "tick/deg")
    public static double ticksPerDeg = 8192.0 * 230.0 / 42.0 / 360.0;
    @Doc(value = "Taret enkoderi ters", expect = "Tareti elle SOLA (yukaridan saat yonunun tersine) cevirince turret.angle ARTAR", live = "turret.angle")
    @CodeOnly public static boolean encoderReversed = false;
    @Doc(value = "Taret servolari ters (ikisi birden)", spin = "turret", expect = "Pozitif guc tareti SOLA cevirir, turret.angle artar", live = "turret.angle")
    @CodeOnly public static boolean servosReversed = false;
    @Doc(value = "turret2 servosu turret1'e gore ters", spin = "turret2", expect = "turret2 tek basina, turret1 ile AYNI yone cevirir (ikisi birlikte vizildamaz)")
    @CodeOnly public static boolean servo2Reversed = false;

    // ---- Zero and switch (@CodeOnly)
    @Doc("When the zero is taken: INIT (recommended; movement after INIT is shown on the INIT screen) or START")
    @CodeOnly public static ZeroAt zeroAt = ZeroAt.INIT;
    @Doc("Where the turret is at INIT: FRONT (aligned to the robot front = 0) or STOP (pushed by hand against the stop = stopDeg)")
    @CodeOnly public static InitAt initAt = InitAt.FRONT;
    @Doc(value = "Angle of the mechanical stop the turret is pushed against BY HAND with initAt STOP (HANDOFF: -148.5). NaN = "
            + "not measured (initAt STOP then warns and the turret gets no power). Measure: INIT with initAt FRONT at the front, push the turret "
            + "by hand to the stop, read 'moved' on the INIT screen", unit = "deg")
    @CodeOnly public static double stopDeg = 54.11;
    @Doc("Magnetic switch: OFF (not read) or WATCH (read for the screen and the run file; never changes the angle)")
    @CodeOnly public static SwitchMode switchMode = SwitchMode.WATCH;

    // ---- Window and power
    /** Cable window lower end (±200 deg / 400 deg toplam — RobotConstants). */
    @Doc(value = "Cable window lower end (±200 deg / 400 deg toplam — RobotConstants)", unit = "deg")
    public static final double minDeg = RobotConstants.TURRET_MIN_DEG;
    /** Cable window upper end (±200 deg / 400 deg toplam — RobotConstants). */
    @Doc(value = "Cable window upper end (±200 deg / 400 deg toplam — RobotConstants)", unit = "deg")
    public static final double maxDeg = RobotConstants.TURRET_MAX_DEG;
    @Doc("Max servo power (0..1; 1.0 removes the old 50% cap)")
    public static double maxPower = 1.0;
    @Doc(value = "On-target tolerance (shot gate). Settling deadband (0 power) is 0.6 times this", unit = "deg")
    public static double toleranceDeg = 2.5;

    // ---- Control mode & Smith Predictor + DOB (2026-12-13 tuned & live-verified on robot: 105139-ff / 105244-vel / 110653-live)
    @CodeOnly @Doc("Position controller mode: SMITH_DOB (Smith Predictor + sticky-zone DOB, default), SMITH (pure Smith Predictor), CASCADE (classic coastCut baseline)")
    public static ControlMode controlMode = ControlMode.SMITH_DOB; // 2026-12-16
    @Doc(value = "Smith Predictor transport + PWM delay L (auto-computed by FF stage from deadTimeSec; 2026-12-18 robot 0.054 s)", unit = "s")
    public static double smithDelaySec = 0.054; // 2026-12-18
    @Doc(value = "Smith Predictor motor acceleration time constant tau_acc (auto-computed by FF stage; 2026-12-18 robot 0.034 s)", unit = "s", advanced = true)
    public static double smithTauAccSec = 0.034; // 2026-12-18
    @Doc(value = "Smith Predictor motor coast/brake time constant tau_brake (auto-computed by VEL stage; 2026-12-18 robot 0.029 s)", unit = "s", advanced = true)
    public static double smithTauBrakeSec = 0.029; // 2026-12-18
    @CodeOnly @Doc(value = "Disturbance Observer gain for SMITH_DOB (0 = off, 0.30 = default saturation-safe sticky-zone adaptation)", advanced = true)
    public static double smithDobGain = 0.30; // 2026-12-13

    // ---- Cascade + Motion Profile + Velocity FF (2026-12-18 tuned + mavi TeleOp SOTM defaults)
    @Doc(value = "Maximum commanded turret velocity (2026-12-18 robot 190)", unit = "deg/s")
    public static double maxVelDegS = 190.0; // 2026-12-18
    @Doc(value = "Servo saturation power: above this the speed no longer grows (2026-12-18 robot 0.340). FF stage writes the lowest power reaching 95% of top speed")
    public static double satPower = 0.340; // 2026-12-18
    @Doc(value = "Gear-safe acceleration slew limit for ramping up / reversing (FF stage measures 0->90% ramp; 2026-12-18 robot 640)", unit = "deg/s^2")
    public static double accelDegS2 = 640.0; // 2026-12-18
    @Doc(value = "Braking curve deceleration (FF measures from braking distance; 2026-12-18 robot 890)", unit = "deg/s^2")
    public static double decelDegS2 = 890.0; // 2026-12-18
    @Doc(value = "Servo dead time for the braking curve (measured 74 ms on 2026-12-18 robot; FF stage measures it)", unit = "s")
    public static double deadTimeSec = 0.074; // 2026-12-18
    @Doc(value = "Outer position loop P gain: desired approach velocity per degree of error near target (2026-12-18 robot 14.0)", unit = "1/s")
    public static double posKP = 14.0; // 2026-12-18
    @Doc(value = "Inner velocity loop P gain: power per (deg/s) of speed error (VEL stage tunes it; 2026-12-18 robot 0.00035)", unit = "pwr/(deg/s)")
    public static double velKP = 0.00035; // 2026-12-18
    @Doc(value = "Inner velocity loop I gain: anti-windup integral (clamped +-0.15 pwr, resets on HOLD/reversal; 2026-12-13 robot 0.0)", unit = "pwr/deg")
    public static double velKI = 0.0; // 2026-12-13
    @Doc(value = "Inner velocity loop D gain: low-pass filtered derivative-on-measurement (opposes sudden acceleration spikes, 0 = off)", unit = "pwr/(deg/s^2)")
    public static double velKD = 0.0; // 2026-12-13
    @Doc("Static breakaway power in + direction (left): used for stall guard and FF model (2026-12-18 robot 0.052)")
    public static double kSPos = 0.052; // 2026-12-18
    @Doc("Static breakaway power in - direction (right, as positive number): used for stall guard and FF model (2026-12-18 robot 0.064)")
    public static double kSNeg = 0.064; // 2026-12-18
    @Doc("Velocity FF model picked by TEST 2 - Turret tunar (LOOCV): TABLE or RATIONAL (2026-12-18 robot RATIONAL)")
    public static FfModel ffModel = FfModel.RATIONAL; // 2026-12-18
    @CodeOnly @Doc(value = "Velocity feedforward table, legacy shared speeds (fallback if ffSpeedsPos/Neg are empty)", unit = "deg/s", advanced = true)
    public static double[] ffSpeeds = {0, 119, 151, 160, 167, 174, 181, 189, 200, 207}; // 2026-12-13
    @Doc(value = "Velocity feedforward table, + direction measured speeds (ascending, deg/s; 2026-12-18 17-pt monotonic)", unit = "deg/s")
    public static double[] ffSpeedsPos = {0.0, 76.1, 76.8, 139.9, 143.7, 145.4, 146.1, 156.9, 158.3, 161.2, 174.5, 176.1, 188.6, 191.0, 197.7, 200.7, 206.3}; // 2026-12-18
    @Doc("Velocity feedforward table, powers for ffSpeedsPos (same length; + direction; 2026-12-18 17-pt monotonic)")
    public static double[] ffPowersPos = {0.052, 0.055, 0.056, 0.057, 0.065, 0.07, 0.08, 0.09, 0.1, 0.12, 0.15, 0.18, 0.23, 0.28, 0.34, 0.4, 0.55}; // 2026-12-18
    @Doc(value = "Velocity feedforward table, - direction measured speeds (ascending, deg/s; 2026-12-18 15-pt)", unit = "deg/s")
    public static double[] ffSpeedsNeg = {0.0, 80.3, 82.7, 86.8, 145.0, 152.1, 153.8, 157.6, 172.3, 174.0, 187.3, 189.7, 197.1, 200.2, 206.6}; // 2026-12-18
    @Doc("Velocity feedforward table, powers for ffSpeedsNeg (same length; - direction as positive numbers; 2026-12-18 15-pt)")
    public static double[] ffPowersNeg = {0.064, 0.065, 0.07, 0.073, 0.074, 0.09, 0.1, 0.12, 0.15, 0.18, 0.23, 0.28, 0.34, 0.4, 0.55}; // 2026-12-18
    @Doc(value = "Shifted Rational FF minimum breakaway speed v0 (+ direction, 0 = classic unshifted 02ce147)", unit = "deg/s", advanced = true)
    public static double ffMinVelPos = 0.0; // 2026-12-13 v5 (unshifted rational)
    @Doc(value = "Rational FF saturation speed (+ direction): p = kS + k*(v-v0)/(Vsat - v) (2026-12-18)", unit = "deg/s", advanced = true)
    public static double ffSatVelPos = 209.1; // 2026-12-18
    @Doc(value = "Rational FF gain (+ direction): p = kS + k*(v-v0)/(Vsat - v) (2026-12-18)", advanced = true)
    public static double ffRatKPos = 0.0119; // 2026-12-18
    @Doc(value = "Shifted Rational FF minimum breakaway speed v0 (- direction, 0 = classic unshifted 02ce147)", unit = "deg/s", advanced = true)
    public static double ffMinVelNeg = 0.0; // 2026-12-13 v5 (unshifted rational)
    @Doc(value = "Rational FF saturation speed (- direction): p = kS + k*(v-v0)/(Vsat - v) (2026-12-18)", unit = "deg/s", advanced = true)
    public static double ffSatVelNeg = 210.1; // 2026-12-18
    @Doc(value = "Rational FF gain (- direction): p = kS + k*(v-v0)/(Vsat - v) (2026-12-18)", advanced = true)
    public static double ffRatKNeg = 0.0136; // 2026-12-18

    // ---- Shooter-ON trims (2026-12-14: neutralized so park->aim swing across 600 RPM never mid-flight brakes or inflates Smith vP)
    @CodeOnly @Doc(value = "Shooter RPM threshold above which shooter-ON turret trims activate", unit = "rpm", advanced = true)
    public static double shooterRpmThreshold = 600.0;
    @CodeOnly @Doc(value = "FF power multiplier (+ direction) while shooter is spinning (1.0 = same as shooter-OFF)", advanced = true)
    public static double shooterFfScalePos = 1.0; // 2026-12-14
    @CodeOnly @Doc(value = "FF power multiplier (- direction) while shooter is spinning (1.0 = same as shooter-OFF)", advanced = true)
    public static double shooterFfScaleNeg = 1.0; // 2026-12-14
    @CodeOnly @Doc(value = "Separate inner velKP while shooter is spinning (< 0 = use base velKP)", advanced = true)
    public static double shooterVelKP = -1.0; // 2026-12-14
    @CodeOnly @Doc(value = "Separate outer posKP while shooter is spinning (< 0 = use base posKP)", advanced = true)
    public static double shooterPosKP = -1.0; // 2026-12-14
    @CodeOnly @Doc(value = "Separate braking decelDegS2 while shooter is spinning (< 0 = use base decelDegS2)", unit = "deg/s^2", advanced = true)
    public static double shooterDecelDegS2 = -1.0; // 2026-12-14

    // ---- A/B options (2026-12-13 live-verified defaults)
    @CodeOnly @Doc(value = "Still target: approach speed floor outside the HOLD deadband (REV CR servos cannot sustain steady motion below ~50 deg/s). 0 = off", unit = "deg/s", advanced = true)
    public static double approachVMinDegS = 50.0;
    @CodeOnly @Doc(value = "Still target: power 0 once the predicted stop distance reaches |e| (coast in). true = smooth single stop without mid-flight slams", advanced = true)
    public static boolean coastCut = true; // 2026-12-13
    @Doc(value = "Pure coast stopping time: stop_dist = |v| * coastSec (measured by VEL stage from high-speed power->0 coasts; 2026-12-18 robot 0.083 s). <= 0 falls back to |v|*td + v^2/(2*decel)", unit = "s", advanced = true)
    public static double coastSec = 0.083; // 2026-12-18
    @CodeOnly @Doc(value = "Slow moving target: if |v_cmd| < this, wait with power 0 until |e| > tolerance, then go at this speed until the error changes sign. 0 = off", unit = "deg/s", advanced = true)
    public static double slowTargetWaitVMin = 0.0;
    @Doc(value = "HOLD deadband enter at this x toleranceDeg when |v| < 20 deg/s (0.75 = 1.88 deg for 2.5 deg tol)", advanced = true)
    public static double holdEnterFrac = 0.75; // 2026-12-18
    @Doc(value = "HOLD deadband exit above this x toleranceDeg (0.96 = 2.40 deg < 2.5 deg shot gate: never freezes outside gate)", advanced = true)
    public static double holdExitFrac = 0.96; // 2026-12-18
    @Doc(value = "Reverse power allowed while spinning against v_cmd (overshoot / direction-reversal braking), cap (0 = coast only, default; 0.15 = active reversal braking)", advanced = true)
    public static double reverseBrakeMax = 0.0; // 2026-12-18
    @CodeOnly @Doc(value = "Still target, spinning above v_cmd + 20 deg/s: FF cut to 0. false = smooth taper into single coastCut (true caused 4x stop-start braking on 13 Dec)", advanced = true)
    public static boolean brakeFfCut = false;

    private static final double EDGE_HOLD_DEG = 20.0;     // aimDeg: wait at the window end up to this far past it
    private static final double TARGET_RESET_DEG = 5.0;   // a target jump this large resets profile / triggers latch retry
    private static final double REST_VEL = 20.0;          // deg/s: slower counts as still (settling / coastCut)
    private static final double TARGET_MOVE_VEL = 4.0;    // deg/s: |fv| above this counts as moving target (below = Pinpoint jitter)
    private static final double AT_TARGET_MAX_VEL = 40.0; // deg/s: faster (relative to the target) is not on target
    private static final int AT_TARGET_LOOPS = 2;         // on target this many loops in a row
    private static final double VEL_FILTER = 0.7;         // weight of the newest velocity sample
    private static final double ACCEL_TAU = 0.0223;       // s: D low-pass time constant (alpha = dt/(tau+dt) = 0.35 at 12 ms)
    private static final double VEL_I_MAX = 0.15;         // max inner velocity integral power (anti-windup cap)
    private static final double VEL_D_MAX = 0.12;         // max inner velocity derivative power
    // Smith Predictor + DOB constants
    private static final int HIST_CAP = 32;               // command history ring buffer (> 300 ms at 10 ms loops)
    private static final double SMITH_WAKE_SEC = 0.035;   // REV CR servo standstill stiction wakeup inside predictor
    private static final double DOB_LOAD_MAX = 0.055;     // max moving DOB friction power offset
    private static final double DOB_STIC_MAX = 0.065;     // max standstill stiction boost power offset
    private static final double MAX_DT = 0.2;             // no power in a loop longer than this
    private static final double INIT_MOVED_WARN_DEG = 1.0;
    private static final double EXT_VEL_MAX_AGE = 0.15;   // s: an older setTargetVelocity is ignored
    private static final double ZERO_SUSPECT_DEG = 20.0;
    // stall guard
    private static final double STALL_EXTRA = 0.05, STALL_VEL = 5.0, STALL_SEC = 0.4, STALL_REST_SEC = 1.0;
    private static final double LATCH_DEG = 1.0;          // second cut within this of the first = latch
    private static final double UNLATCH_DEG = 3.0;        // moved this far from the cut / latch point = turning again
    private static final int JUMP_RETRIES = 2;            // latched: new targets that get one retry, until it moves again

    /** What the caller asked for (not to be confused with Mode, which says how this loop's power was made). */
    private enum Cmd { OFF, POSITION, VELOCITY, MANUAL }

    private final CRServo servo1, servo2;
    private final DcMotorEx encoder;
    private final TurretSwitch sw;
    private boolean swPrev = false;
    private double zeroSuspectDeg = Double.NaN; // last suspect ON edge: reading - calibration (deg); NaN = none
    private final ElapsedTime loopTimer = new ElapsedTime();

    private Cmd cmd = Cmd.OFF;
    private Mode outMode = Mode.OFF;
    private boolean started = false;
    // zero
    private int zeroTicks;
    private boolean zeroCarried = false;
    private String zeroSource = "-";
    // command / state
    private double targetDeg = 0.0, velCmdDegS = 0.0, manualPower = 0.0;
    private ServoMask manualMask = ServoMask.BOTH, lastWrittenMask = ServoMask.BOTH;
    private boolean edgeHold = false;
    private double angle = 0.0, velocity = 0.0, power = 0.0, lastWritten = Double.NaN;
    private boolean primed = false;
    private boolean lastFresh = false;     // previous loop was fresh: the D path skips the first loop after a SKIP
    private int onTargetLoops = 0;
    // cascade control state (all exposed for RunFile / TurretTunar debugging)
    private double shooterRpm = 0.0;
    private double profileVel = 0.0;       // slew-limited desired velocity v_cmd (deg/s)
    private double velIntegral = 0.0;      // bounded inner velocity integral (power units, +-VEL_I_MAX)
    private double filtAccel = 0.0;
    private double lastVBrake = 0.0, lastVRaw = 0.0;
    private double lastFF = 0.0, lastVelFb = 0.0;
    private double lastVelP = 0.0, lastVelI = 0.0, lastVelD = 0.0;
    private boolean lastBrakingCut = false;
    private boolean holding = false;       // hysteresis latch: enter HOLD at holdEnterFrac*tol (when slow), exit above holdExitFrac*tol
    private double slowGoDir = 0.0;        // A/B slowTargetWaitVMin: direction of the current catch-up burst (0 = waiting)
    // Smith Predictor + DOB state (zero heap allocation ring buffer)
    private final double[] histU = new double[HIST_CAP];
    private final double[] histDt = new double[HIST_CAP];
    private int histHead = 0, histCount = 0;
    private double dobLoadPos = 0.0, dobLoadNeg = 0.0;
    private double dobSticPos = 0.0, dobSticNeg = 0.0;
    private double vHatDel = 0.0;
    private double uDelSteadyT = 0.0, uDelDir = 0.0;
    private double stillPushT = 0.0, stillPushDir = 0.0, stillStartA = 0.0;
    private double lastPredA = 0.0, lastPredV = 0.0;
    private TestParams testParams = null;
    private double targetVel = 0.0, lastTarget = Double.NaN, lastDTarget = 0.0;
    private double extVel = 0.0;           // caller's target velocity (robot turn + bearing change), deg/s
    private final ElapsedTime extVelAge = new ElapsedTime();
    private boolean extVelSet = false;
    // stall guard
    private double pushSec = 0.0, restSec = 0.0;
    private double cutDeg = 0.0, latchDeg = 0.0;
    private int retries = 0;
    private boolean cutOnce = false, latched = false;
    // magnetic switch homing state
    private HomingState homingState = HomingState.IDLE;
    private String homingStatus = "IDLE";
    private double lastHomingShiftDeg = Double.NaN;
    private double lastHomingUpEdgeDeg = Double.NaN;
    private double lastHomingDownEdgeDeg = Double.NaN;
    private boolean homingFinishPending = false;
    private int homingSeq = 0;
    private double homeTotalSec = 0.0;
    private double homePhaseSec = 0.0;
    private double homePauseRemSec = 0.0;
    private HomingState homeNextAfterPause = HomingState.IDLE;
    private double homeStartDeg = 0.0;
    private boolean homeClearedSwitch = false;
    private double homeClearOffDeg = 0.0;
    private double homeStallSec = 0.0;
    private double homeEdgeUpDeg = Double.NaN;
    private double homeEdgeDownDeg = Double.NaN;
    private double homeBoost = 0.0;
    private double lastHomeOut = 0.0;
    private int homeRefineRetries = 0;

    public Turret(HardwareMap hardwareMap) {
        servo1 = hardwareMap.get(CRServo.class, "turret1");
        servo2 = hardwareMap.get(CRServo.class, "turret2");
        if (encoderPort.startsWith("shooter")) // the shooter's velocity is read on that port
            throw new IllegalArgumentException("Turret.encoderPort shooter portu olamaz (shooter hizi oradan okunur). m0 ya da m3 kullan.");
        encoder = hardwareMap.get(DcMotorEx.class, encoderPort);
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // does not reset the count
        sw = new TurretSwitch(hardwareMap);
        zeroHere("INIT alignment");
        writePower(0.0);
    }

    // ================================================================== commands
    /** Target angle (window angle); clipped to the window. */
    public void setTargetDeg(double deg) {
        edgeHold = false;
        setTarget(deg);
    }

    /**
     * Wanted direction (any turn, e.g. AimSolver's -180..180). Of the equivalents inside the window, the one nearest the
     * CURRENT TARGET is picked: once on a side the turret stays there up to the window end. A direction at most 20 degrees past
     * the end waits at the end (no full turn); beyond that it goes to the other equivalent.
     * @return false: direction outside the window, turret waiting at the end (no shot)
     */
    public boolean aimDeg(double desiredDeg) {
        if (Double.isNaN(desiredDeg) || Double.isInfinite(desiredDeg)) return false;
        double ref = cmd == Cmd.POSITION ? targetDeg : readAngle();
        double near = ref + wrap180(desiredDeg - ref);
        double other = near > maxDeg ? near - 360.0 : near + 360.0;
        boolean nearIn = near >= minDeg && near <= maxDeg, otherIn = other >= minDeg && other <= maxDeg;
        edgeHold = !nearIn && !(otherIn && Math.max(near - maxDeg, minDeg - near) > EDGE_HOLD_DEG);
        setTarget(nearIn || edgeHold ? near : otherIn ? other : near); // setTarget clips to the window end
        return !edgeHold;
    }

    /**
     * Velocity the target moves at now (deg/s, turret frame): bearing change minus the robot's turn rate (Pinpoint heading
     * rate). Call every loop with aimDeg; it replaces the target velocity guessed from target changes (which lags a loop
     * and is noisy). Older than 0.15 s = ignored. It feeds the cascade outer velocity sum only; the aim is not shifted.
     */
    public void setTargetVelocity(double degPerSec) {
        if (isHoming()) return;
        if (Double.isNaN(degPerSec) || Double.isInfinite(degPerSec)) return;
        extVel = degPerSec;
        extVelSet = true;
        extVelAge.reset();
    }

    /** Closed-loop velocity command (TurretTunar VEL stage). Uses the real inner velocity loop, stall guard and limits. Clears a latch. */
    public void setVelocityCmd(double degPerSec) {
        if (isHoming()) cancelHoming("VELOCITY");
        double vmax = Math.max(20.0, pMaxVel());
        velCmdDegS = Double.isNaN(degPerSec) || Double.isInfinite(degPerSec) ? 0.0 : Range.clip(degPerSec, -vmax, vmax);
        setCmd(Cmd.VELOCITY);
        clearLatch();
    }

    /** Manual power (tests; recovery). Power toward outside the window is still cut. Clears a latch. */
    public void setManualPower(double p) {
        setManualPower(p, ServoMask.BOTH);
    }

    /** Manual power to a single servo or both (TEST 2 SERVO check). Resets to BOTH on any other command or stop(). */
    public void setManualPower(double p, ServoMask mask) {
        if (isHoming()) cancelHoming("MANUAL");
        double mp = pMaxPower();
        manualPower = Double.isNaN(p) ? 0.0 : Range.clip(p, -mp, mp);
        manualMask = mask != null ? mask : ServoMask.BOTH;
        setCmd(Cmd.MANUAL);
        clearLatch();
    }

    /** Cut power; turret free until the next command. Clears a latch. */
    public void stop() {
        if (isHoming()) cancelHoming("STOP");
        manualMask = ServoMask.BOTH;
        setCmd(Cmd.OFF);
        clearLatch();
        writePower(0.0);
    }

    /** Shooter's MEASURED wheel RPM (kept for callers & telemetry). */
    public void setShooterRpm(double rpm) {
        shooterRpm = Double.isNaN(rpm) ? 0.0 : Math.abs(rpm);
    }

    /** Instance-only parameter overrides for TurretTunarCore; null = back to static settings. */
    public void setTestParams(TestParams params) {
        this.testParams = params;
    }

    private void setTarget(double deg) {
        if (isHoming()) return; // homing owns turret motion until DONE/FAILED/cancel
        if (Double.isNaN(deg) || Double.isInfinite(deg)) return; // bad target: keep the old one
        double t = Range.clip(deg, minDeg, maxDeg);
        if (Math.abs(t - targetDeg) >= TARGET_RESET_DEG) {
            if (profileVel * (t - angle) <= 0.0) {
                profileVel = velocity;
                velIntegral = 0.0;
                clearStiction();
            }
            holding = false;
            if (latched && retries < JUMP_RETRIES) { // one retry: cutOnce stays, so 0.4 s more without moving latches again
                retries++;
                latched = false;
                pushSec = 0.0;
                restSec = 0.0;
                RobotLog.ii("TARET", "STALL LATCH: new target, one retry");
            }
        }
        if (Math.abs(t - angle) > tol()) onTargetLoops = 0; // shot gate closes at once, not one loop later
        targetDeg = t;
        setCmd(Cmd.POSITION);
    }

    private void setCmd(Cmd c) {
        if (c != Cmd.MANUAL) manualMask = ServoMask.BOTH;
        if (c == cmd) return;
        cmd = c;
        profileVel = velocity;
        velIntegral = 0.0;
        clearStiction();
        holding = false;
        slowGoDir = 0.0;
        pushSec = 0.0;
        restSec = 0.0;
        onTargetLoops = 0;
    }

    // ================================================================== zero
    /** The turret is at its INIT reference now (front, or against the stop with initAt STOP). Clears a latch. */
    public void zeroHere() {
        zeroHere("manual (zeroHere)");
        clearLatch();
    }

    /** initAt STOP without a measured stopDeg: the zero is unknown, the turret gets no power. */
    public static boolean stopUnset() { return initAt == InitAt.STOP && Double.isNaN(stopDeg); }

    /** Angle of the INIT reference: 0 (front) or stopDeg (initAt STOP with a known stop). */
    public static double initAngleDeg() {
        return initAt == InitAt.STOP && !Double.isNaN(stopDeg) ? stopDeg : 0.0;
    }

    private void zeroHere(String source) {
        zeroTicks = encoder.getCurrentPosition();
        shiftZero(initAngleDeg());
        zeroCarried = false;
        zeroSource = source + (initAngleDeg() != 0.0 ? String.format(Locale.US, " (stop %.1f)", initAngleDeg()) : "");
        RobotLog.ii("TARET", "ZERO: " + zeroSource);
    }

    /** Shift the zero: every reading becomes diffDeg larger. */
    private void shiftZero(double diffDeg) {
        double sign = encoderReversed ? -1.0 : 1.0;
        zeroTicks -= (int) Math.round(sign * diffDeg * ticksPerDeg);
        primed = false; // new frame: velocity restarts
        resetSmith();
        zeroSuspectDeg = Double.NaN;
    }

    /**
     * Carry the zero from auto to TeleOp (raw encoder ticks). Call in TeleOp init(), BEFORE START: a carried zero is not
     * retaken at START.
     */
    public void setZeroTicks(int rawZero) {
        double before = readAngle();
        zeroTicks = rawZero;
        zeroCarried = true;
        zeroSource = "from auto";
        primed = false;
        resetSmith();
        zeroSuspectDeg = Double.NaN;
        RobotLog.ii("TARET", String.format(Locale.US, "ZERO: carried from auto (diff from INIT alignment %.1f)", before - readAngle()));
    }

    public int zeroTicks() { return zeroTicks; }

    /** Once in OpMode start(). With zeroAt START and no zero from auto, the zero is taken here. */
    public void onStart() {
        started = true;
        if (zeroAt == ZeroAt.START && !zeroCarried) {
            RobotLog.ii("TARET", String.format(Locale.US, "ZERO: moved %.1f degrees from INIT to START", readAngle()));
            zeroHere("START alignment");
        }
    }

    /** In INIT: how far the turret moved since the zero was taken (NaN if it came from auto). */
    public double movedSinceZeroDeg() { return zeroCarried ? Double.NaN : readAngle() - initAngleDeg(); }

    /** One line for the INIT screen: zero source and any warning. */
    public String zeroLine() {
        double m = movedSinceZeroDeg();
        if (Double.isNaN(m)) return "Turret zero: from auto";
        String s = String.format(Locale.US, "Turret zero: %s (not from auto), moved %.1f degrees since", zeroSource, m);
        if (initAt == InitAt.STOP && Double.isNaN(stopDeg)) s += "  !! initAt STOP but stopDeg not set: TURRET WILL NOT MOVE";
        else if (Math.abs(m) > INIT_MOVED_WARN_DEG && zeroAt == ZeroAt.INIT)
            s += initAngleDeg() != 0.0 ? "  !! TURRET MOVED: push it against the stop, INIT again" : "  !! TURRET MOVED: align, INIT again";
        return s;
    }

    public String zeroSource() { return zeroSource; }

    // ================================================================== loop
    /** Once per loop, AFTER the bulk read (Hubs.update). */
    public void update() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        double a = readAngle();
        double prevAngle = angle;
        boolean fresh = primed && dt > 1e-4 && dt < MAX_DT;
        // velocity from the position change (the hub's velocity field overflows above ~260 deg/s on this encoder)
        double oldVel = velocity;
        velocity = fresh ? VEL_FILTER * (a - angle) / dt + (1.0 - VEL_FILTER) * velocity : 0.0;
        // D: first fresh loop after a SKIP has no valid previous velocity (it was 0): no accel sample, no kick
        double accAlpha = dt / (ACCEL_TAU + dt);
        filtAccel = fresh && lastFresh ? accAlpha * (velocity - oldVel) / dt + (1.0 - accAlpha) * filtAccel : 0.0;
        lastFresh = fresh;
        boolean homingActive = isHoming();
        boolean swOn = sw.active();
        boolean swRisingEdge = false;
        if (switchMode != SwitchMode.OFF || homingActive) {
            swOn = sw.poll();
            swRisingEdge = swOn && !swPrev && fresh;
            if (swRisingEdge && !homingActive) checkSwitchEdge(0.5 * (prevAngle + a)); // prevAngle = last loop's reading
            swPrev = swOn;
        }
        angle = a;
        primed = true;
        updateTargetVel(dt, fresh);
        if (fresh) {
            updateDob(dt);
        } else {
            resetSmith();
        }

        double out;
        if (homingActive) {
            if (!started) {
                out = 0.0; profileVel = velocity; velIntegral = 0.0; clearStiction(); holding = false; clearDebugTerms(); outMode = Mode.OFF;
            } else if (!fresh) {
                out = 0.0; profileVel = velocity; velIntegral = 0.0; clearStiction(); clearDebugTerms(); outMode = Mode.SKIP;
            } else {
                out = stepHoming(prevAngle, a, dt, swOn, swRisingEdge);
            }
        } else if (!started || cmd == Cmd.OFF || stopUnset()) {
            out = 0.0; profileVel = velocity; velIntegral = 0.0; clearStiction(); holding = false; clearDebugTerms(); outMode = Mode.OFF;
        } else if (!fresh) {
            out = 0.0; profileVel = velocity; velIntegral = 0.0; clearStiction(); clearDebugTerms(); outMode = Mode.SKIP;
        } else if (cmd == Cmd.MANUAL) {
            out = manualPower; profileVel = velocity; velIntegral = 0.0; clearStiction(); holding = false; clearDebugTerms(); outMode = Mode.MANUAL;
        } else {
            out = guarded(a, dt); // sets outMode
        }
        if (!homingActive && ((a >= maxDeg && out > 0.0) || (a <= minDeg && out < 0.0))) {
            out = 0.0; profileVel = 0.0; velIntegral = 0.0; clearStiction(); clearDebugTerms(); outMode = Mode.LIMIT;
        }
        if (fresh) recordHist(out, dt);
        writePower(out);

        // shot gate: close enough and still RELATIVE to the target (never while homing)
        boolean on = !homingActive && !isHoming() && cmd == Cmd.POSITION
                && Math.abs(targetDeg - angle) <= tol() && Math.abs(velocity - feedVel()) < AT_TARGET_MAX_VEL;
        onTargetLoops = on ? onTargetLoops + 1 : 0;
    }

    /** Switch turned ON at edgeDeg (this frame): far from its calibrated angle = the hand zero looks wrong. Warning only. */
    private void checkSwitchEdge(double edgeDeg) {
        if (!TurretSwitch.calibrated || Math.abs(velocity) < 2.0) return; // direction unknown
        double ref = velocity > 0.0 ? TurretSwitch.UP_ON_DEG : TurretSwitch.DOWN_ON_DEG;
        double diff = edgeDeg - ref;
        zeroSuspectDeg = Math.abs(diff) > ZERO_SUSPECT_DEG ? diff : Double.NaN; // a later good edge clears it
        if (!Double.isNaN(zeroSuspectDeg))
            RobotLog.ii("TARET", String.format(Locale.US, "ZERO SUSPECT: switch %s edge read %.1f, calibrated %.1f (%+.1f deg); zero not changed",
                    velocity > 0.0 ? "up" : "down", edgeDeg, ref, diff));
    }

    private void updateTargetVel(double dt, boolean fresh) {
        double d = Double.isNaN(lastTarget) ? 0.0 : targetDeg - lastTarget;
        boolean moving = d * lastDTarget > 0.0 && Math.abs(d) < TARGET_RESET_DEG;
        targetVel = cmd == Cmd.POSITION && fresh && moving ? VEL_FILTER * d / dt + (1.0 - VEL_FILTER) * targetVel : 0.0;
        lastTarget = targetDeg;
        lastDTarget = d;
    }

    /** Position / velocity control through the stall guard. */
    private double guarded(double a, double dt) {
        outMode = Mode.STALL;
        if (latched) {
            profileVel = 0.0; velIntegral = 0.0; clearDebugTerms();
            if (Math.abs(a - latchDeg) < UNLATCH_DEG) return 0.0;
            clearLatch();
            RobotLog.ii("TARET", "STALL LATCH cleared: turret moved 3 deg");
        }
        if (restSec > 0.0) {
            restSec -= dt;
            profileVel = 0.0; velIntegral = 0.0; clearDebugTerms();
            return 0.0;
        }
        double out = cmd == Cmd.VELOCITY ? controlVelocity(dt) : control(targetDeg - a, dt); // sets outMode
        boolean pushing = Math.abs(out) > (out > 0.0 ? pKSPos() : pKSNeg()) + STALL_EXTRA && Math.abs(velocity) < STALL_VEL;
        pushSec = pushing ? pushSec + dt : 0.0;
        if (cutOnce && Math.abs(a - cutDeg) >= UNLATCH_DEG) { cutOnce = false; retries = 0; } // it turns: forget the cut
        if (pushSec <= STALL_SEC) return out;
        outMode = Mode.STALL;
        pushSec = 0.0;
        restSec = STALL_REST_SEC;
        profileVel = 0.0;
        velIntegral = 0.0;
        clearDebugTerms();
        if (cutOnce && Math.abs(a - cutDeg) < LATCH_DEG) {
            latched = true;
            latchDeg = a;
            RobotLog.ii("TARET", String.format(Locale.US, "STALL LATCH at %.1f: did not move, power off until it moves, a new target or gp2 back", a));
        } else {
            cutOnce = true;
            cutDeg = a;
            RobotLog.ii("TARET", String.format(Locale.US, "STALL at %.1f: power off 1 s", a));
        }
        return 0.0;
    }

    /**
     * Position controller: dispatches between SMITH_DOB (default), SMITH (pure predictor), and CASCADE (classic coastCut).
     * e = target - angle (degrees). Sets outMode.
     */
    private double control(double e, double dt) {
        double fv = feedVel();
        boolean targetMoving = Math.abs(fv) > TARGET_MOVE_VEL;

        // Settling deadband with hysteresis: enter HOLD only when actually slow (|v| < REST_VEL) inside holdEnter*tol,
        // exit above holdExit*tol (<= 1.0*tol so it never freezes outside the shot gate)
        double ae = Math.abs(e);
        if (targetMoving || ae > pHoldExit() * tol()) holding = false;
        else if (ae <= pHoldEnter() * tol() && Math.abs(velocity) < REST_VEL) holding = true;
        if (holding) {
            profileVel = 0.0;
            velIntegral = 0.0;
            clearStiction();
            clearDebugTerms();
            outMode = Math.abs(velocity) < REST_VEL ? Mode.HOLD : Mode.CASCADE;
            return 0.0;
        }
        if (targetMoving) clearStiction();

        ControlMode cm = pControlMode();
        if (cm != ControlMode.CASCADE) {
            return controlSmith(e, fv, targetMoving, cm == ControlMode.SMITH_DOB, dt);
        }

        double vMax = Math.max(20.0, pMaxVel());
        double aDec = Math.max(20.0, pDecel());
        double td = Math.max(0.0, pDeadTime());
        double kpPos = Math.max(0.0, pPosKP());

        // Single smooth coast cut (still target): cut power to 0 once predicted stop distance reaches |e|
        if (!targetMoving && pCoastCut() && velocity * e > 0.0 && Math.abs(velocity) > REST_VEL) {
            double av = Math.abs(velocity);
            double cs = pCoastSec();
            double stopDist = cs > 0.0 ? av * cs : av * td + av * av / (2.0 * aDec);
            if (stopDist >= ae) {
                profileVel = velocity;
                velIntegral = 0.0;
                clearDebugTerms();
                lastBrakingCut = true;
                outMode = Mode.CASCADE;
                return 0.0;
            }
        }

        // Outer loop: dead-time-aware braking curve smoothly blended with linear proportional near target
        double atd = aDec * td;
        double vBrake = -atd + Math.sqrt(atd * atd + 2.0 * aDec * ae);
        double vApproach = Math.signum(e) * Math.min(vMax, Math.min(kpPos * ae, vBrake));
        double vMinA = pApproachVMin();
        if (!targetMoving && vMinA > 0.0 && Math.abs(vApproach) < vMinA) vApproach = Math.signum(e) * Math.min(vMinA, vMax);
        double vRaw = Range.clip(fv + vApproach, -vMax, vMax);
        lastVBrake = Math.signum(e) * vBrake;
        lastVRaw = vRaw;

        // A/B: slow moving target: wait (power 0) until |e| > tol, then go at vMin until the error changes sign
        double vW = pSlowWait();
        if (targetMoving && vW > 0.0 && Math.abs(vRaw) < vW) {
            if (slowGoDir != 0.0 && e * slowGoDir <= 0.0) slowGoDir = 0.0;
            if (slowGoDir == 0.0 && ae > tol()) slowGoDir = Math.signum(e);
            if (slowGoDir == 0.0) {
                profileVel = velocity;
                velIntegral = 0.0;
                clearDebugTerms();
                outMode = Mode.CASCADE;
                return 0.0;
            }
            vRaw = slowGoDir * Math.min(vW, vMax);
            lastVRaw = vRaw;
        } else {
            slowGoDir = 0.0;
        }

        // Gear-safe acceleration slew limit (braking toward 0 is immediate)
        slewProfileVel(vRaw, dt, !targetMoving ? vMinA : 0.0);

        outMode = Mode.CASCADE;
        return innerVelocityPower(profileVel, velocity, !targetMoving, dt, 0.0, 0.0);
    }

    /**
     * Smith Predictor + Saturation-Safe Disturbance Observer controller.
     * Integrates the last L = smithDelaySec of in-flight commands from actual (angle, velocity) through the
     * calibrated inverse FF model (RATIONAL or TABLE) and tau_acc / tau_brake, eliminating dead-time limit cycles.
     */
    private double controlSmith(double e, double fv, boolean targetMoving, boolean useDob, double dt) {
        double L = pSmithDelay();
        double tauBrake = pSmithTauBrake();
        predictState(L, useDob);
        double aP = lastPredA, vP = lastPredV;

        double vMax = Math.max(20.0, pMaxVel());
        double aDec = Math.max(20.0, pDecel());
        double kpPos = Math.max(0.0, pPosKP());
        double vRaw;

        if (!targetMoving) {
            // Inside HOLD deadband and not moving away: coast cleanly to 0 rather than firing an approach pulse
            if (Math.abs(e) <= pHoldEnter() * tol() && velocity * e >= 0.0) {
                profileVel = velocity;
                velIntegral = 0.0;
                clearDebugTerms();
                lastBrakingCut = true;
                outMode = Mode.CASCADE;
                return 0.0;
            }
            // High-speed single coast cut using measured coastSec:
            // at high speed, if in-flight commands are already decelerating (|vP| < |v|), blend v and vP to avoid cutting early.
            if (pCoastCut() && velocity * e > 0.0 && Math.abs(velocity) > REST_VEL) {
                double av = Math.abs(velocity);
                double cs = pCoastSec();
                double avEff = (av > 100.0 && vP * velocity > 0.0 && Math.abs(vP) < av) ? 0.5 * (av + Math.abs(vP)) : av;
                double stopDist = cs > 0.0 ? avEff * cs : av * pDeadTime() + av * av / (2.0 * aDec);
                if (stopDist >= Math.abs(e)) {
                    profileVel = velocity;
                    velIntegral = 0.0;
                    clearDebugTerms();
                    lastBrakingCut = true;
                    outMode = Mode.CASCADE;
                    return 0.0;
                }
            }
            double aStop = aP + vP * tauBrake;
            double eStop = targetDeg - aStop;
            if (e * eStop <= 0.0) {
                profileVel = vP;
                velIntegral = 0.0;
                clearDebugTerms();
                lastBrakingCut = true;
                outMode = Mode.CASCADE;
                return 0.0;
            }
            double aeC = Math.abs(eStop);
            double vMinA = pApproachVMin();
            double vMag = Math.min(vMax, kpPos * aeC);
            if (vMinA > 0.0) vMag = Math.max(vMag, Math.min(vMinA, vMax));
            double vApp = Math.signum(eStop) * vMag;
            vRaw = Range.clip(vApp, -vMax, vMax);
            lastVBrake = vApp;
            lastVRaw = vRaw;
        } else {
            double ePred = (targetDeg + fv * L) - aP;
            double aeC = Math.abs(ePred);
            double vBrake = Math.sqrt(Math.max(0.0, 2.0 * aDec * aeC));
            double vApp = Math.signum(ePred) * Math.min(vMax, Math.min(kpPos * aeC, vBrake));
            vRaw = Range.clip(fv + vApp, -vMax, vMax);
            lastVBrake = Math.signum(ePred) * vBrake;
            lastVRaw = vRaw;
        }

        slewProfileVel(vRaw, dt, !targetMoving ? pApproachVMin() : 0.0);
        double lp = (useDob ? dobLoadPos : 0.0) + dobSticPos;
        double ln = (useDob ? dobLoadNeg : 0.0) + dobSticNeg;
        outMode = Mode.CASCADE;
        return innerVelocityPower(profileVel, vP, !targetMoving, dt, lp, ln);
    }

    /** Closed-loop velocity command path (TurretTunar VEL stage). */
    private double controlVelocity(double dt) {
        lastVBrake = 0.0;
        lastVRaw = velCmdDegS;
        slewProfileVel(velCmdDegS, dt, 0.0);
        outMode = Mode.CASCADE;
        return innerVelocityPower(profileVel, velocity, false, dt, 0.0, 0.0);
    }

    // ---- Smith Predictor & Disturbance Observer helpers (zero heap allocation)
    private void recordHist(double u, double dt) {
        histU[histHead] = u;
        histDt[histHead] = dt;
        histHead = (histHead + 1) % HIST_CAP;
        if (histCount < HIST_CAP) histCount++;
    }

    private double delayedCmd(double L) {
        double rem = L;
        for (int i = 0; i < histCount; i++) {
            int idx = (histHead - 1 - i + HIST_CAP) % HIST_CAP;
            rem -= histDt[idx];
            if (rem <= 0.0) return histU[idx];
        }
        return 0.0;
    }

    private void updateDob(double dt) {
        double L = pSmithDelay();
        double uDel = delayedCmd(L);
        double vSsDel = modelVel(uDel, dobLoadPos, dobLoadNeg);
        double tau = (vSsDel == 0.0 || vSsDel * vHatDel < 0.0) ? pSmithTauBrake() : pSmithTauAcc();
        vHatDel += (vSsDel - vHatDel) * Math.min(1.0, dt / Math.max(0.005, tau));

        double dobGain = pSmithDobGain();
        boolean useDob = pControlMode() == ControlMode.SMITH_DOB && dobGain > 0.0;
        if (!useDob) {
            dobLoadPos = 0.0;
            dobLoadNeg = 0.0;
        }

        double ksD = uDel > 0.0 ? pKSPos() : pKSNeg();
        if (Math.abs(uDel) > ksD + 0.006) {
            double d = uDel > 0.0 ? 1.0 : -1.0;
            if (d == uDelDir) uDelSteadyT += dt;
            else { uDelDir = d; uDelSteadyT = dt; }
        } else {
            uDelDir = 0.0;
            uDelSteadyT = 0.0;
        }

        // 1. Moving DOB (SMITH_DOB only): only below 85% saturation power and after >= 65 ms steady push
        if (useDob && uDelSteadyT >= 0.065 && Math.abs(uDel) < 0.85 * pSatPower()
                && Math.abs(velocity) > 15.0 && uDelDir * velocity > 0.0) {
            double d = uDelDir;
            double vRes = d * (vHatDel - velocity);
            if (Math.abs(vRes) > 20.0) {
                double vEff = Math.signum(vRes) * (Math.abs(vRes) - 20.0);
                double dpRate = Range.clip(vEff * 0.0030 * dobGain, -0.15, 0.25);
                if (d > 0.0) dobLoadPos = Range.clip(dobLoadPos + dpRate * dt, 0.0, DOB_LOAD_MAX);
                else dobLoadNeg = Range.clip(dobLoadNeg + dpRate * dt, 0.0, DOB_LOAD_MAX);
            } else {
                double relax = Math.max(0.0, 1.0 - 2.0 * dt);
                if (d > 0.0) dobLoadPos *= relax;
                else dobLoadNeg *= relax;
            }
            double sticDecay = Math.max(0.0, 1.0 - 10.0 * dt);
            dobSticPos *= sticDecay;
            dobSticNeg *= sticDecay;
        } else if (useDob && Math.abs(uDel) < 1e-3 && Math.abs(velocity) < 5.0) {
            double decay = Math.max(0.0, 1.0 - 1.5 * dt);
            dobLoadPos *= decay;
            dobLoadNeg *= decay;
        }

        // 2. Standstill stuck detector (both SMITH and SMITH_DOB): triggers if turret hasn't budged > 0.35 deg
        //    after > 120 ms delayed push above kS (prevents phantom predictor stall under shooter load / high stiction)
        if (Math.abs(velocity) < 8.0 && Math.abs(uDel) > ksD + 0.002) {
            double d = uDel > 0.0 ? 1.0 : -1.0;
            if (d != stillPushDir) {
                stillPushDir = d;
                stillPushT = 0.0;
                stillStartA = angle;
            }
            stillPushT += dt;
            if (Math.abs(angle - stillStartA) > 0.35) {
                stillPushT = 0.0;
                stillStartA = angle;
                dobSticPos *= 0.4;
                dobSticNeg *= 0.4;
            } else if (stillPushT > 0.120) {
                if (d > 0.0) dobSticPos = Math.min(DOB_STIC_MAX, dobSticPos + 0.15 * dt);
                else dobSticNeg = Math.min(DOB_STIC_MAX, dobSticNeg + 0.15 * dt);
            }
        } else if (Math.abs(velocity) > 15.0) {
            stillPushT = 0.0;
            stillPushDir = 0.0;
            double sticDecay = Math.max(0.0, 1.0 - 14.0 * dt);
            dobSticPos *= sticDecay;
            dobSticNeg *= sticDecay;
        }
    }

    /** Forward-integrate real (angle, velocity) over the last L seconds of buffered commands. */
    private void predictState(double L, boolean useDob) {
        if (stillPushT > 0.120 && Math.abs(velocity) < 5.0) {
            // Demonstrably stuck against static friction: do not hallucinate phantom breakaway speed
            lastPredA = angle;
            lastPredV = velocity;
            return;
        }
        int n = 0;
        double rem = L;
        double partialDt = 0.0;
        while (n < histCount && rem > 1e-9) {
            int idx = (histHead - 1 - n + HIST_CAP) % HIST_CAP;
            double d = histDt[idx];
            if (d >= rem) {
                partialDt = rem;
                n++;
                break;
            }
            rem -= d;
            partialDt = d;
            n++;
        }

        double aP = angle, vP = velocity;
        double lp = (useDob ? dobLoadPos : 0.0) + dobSticPos;
        double ln = (useDob ? dobLoadNeg : 0.0) + dobSticNeg;
        double tauAcc = pSmithTauAcc(), tauBrake = pSmithTauBrake();
        double wakeRem = Math.abs(vP) < 5.0 ? SMITH_WAKE_SEC : 0.0;

        for (int k = n - 1; k >= 0; k--) {
            int idx = (histHead - 1 - k + HIST_CAP) % HIST_CAP;
            double u = histU[idx];
            double dtStep = (k == n - 1) ? partialDt : histDt[idx];
            double vSs = modelVel(u, lp, ln);
            double dtEff;
            if (wakeRem > 0.0 && Math.abs(vSs) > 1.0) {
                double eat = Math.min(dtStep, wakeRem);
                wakeRem -= eat;
                dtEff = dtStep - eat;
                if (dtEff <= 1e-9) continue;
            } else {
                if (Math.abs(vSs) <= 1.0 && Math.abs(vP) < 5.0) {
                    wakeRem = SMITH_WAKE_SEC;
                }
                dtEff = dtStep;
            }
            boolean powerOffOrRev = Math.abs(u) < 1e-3 || u * vP < 0.0;
            double tau = powerOffOrRev ? tauBrake : tauAcc;
            // While already spinning, sub-kS power in the same direction (e.g. 0.045..0.052) does not hard-brake
            if (!powerOffOrRev && vSs == 0.0 && Math.abs(vP) > REST_VEL) {
                vP *= Math.max(0.0, 1.0 - dtEff / Math.max(0.06, 2.0 * tauAcc));
            } else {
                vP += (vSs - vP) * Math.min(1.0, dtEff / Math.max(0.005, tau));
            }
            aP += vP * dtEff;
        }
        lastPredA = aP;
        lastPredV = vP;
    }

    /** Inverse FF curve: steady-state velocity (deg/s) produced by servo power u with extra friction loadPos/loadNeg. */
    private double modelVel(double u, double loadPos, double loadNeg) {
        double au = Math.abs(u);
        if (au < 1e-4) return 0.0;
        boolean pos = u >= 0.0;
        double ks = (pos ? pKSPos() : pKSNeg()) + (pos ? loadPos : loadNeg);
        double dp = au - ks;
        if (dp <= 0.0) return 0.0;
        if (shooterActive()) {
            double sc = pos ? pShooterFfScalePos() : pShooterFfScaleNeg();
            if (sc > 0.5 && sc < 2.0) dp /= sc;
        }

        double v;
        if (pFfModel() == FfModel.RATIONAL) {
            double v0 = pos ? pFfMinVelPos() : pFfMinVelNeg();
            double vsat = pos ? pFfSatVelPos() : pFfSatVelNeg();
            double rk = pos ? pFfRatKPos() : pFfRatKNeg();
            if (vsat > Math.max(10.0, v0 + 5.0) && rk > 0.0) {
                v = Math.max(0.0, v0) + (vsat - Math.max(0.0, v0)) * dp / (dp + rk);
            } else {
                v = tableModelVel(ks + dp, ks, pos);
            }
        } else {
            v = tableModelVel(ks + dp, ks, pos);
        }
        return Math.signum(u) * v;
    }

    private double tableModelVel(double effP, double ks, boolean pos) {
        double[] sp = pos ? pFfSpeedsPos() : pFfSpeedsNeg();
        double[] pp = pos ? pFfPowersPos() : pFfPowersNeg();
        int n = Math.min(sp.length, pp.length);
        if (n < 1 || effP <= ks) return 0.0;
        // Shift table powers by (ks - nominal_ks) so DOB load shifts the table cleanly
        double shift = ks - (pos ? pKSPos() : pKSNeg());
        double pAdj = effP - shift;
        if (pAdj <= pp[0]) {
            double nomKs = pos ? pKSPos() : pKSNeg();
            double denom = pp[0] - nomKs;
            return denom > 1e-6 ? sp[0] * Math.max(0.0, (pAdj - nomKs) / denom) : sp[0];
        }
        for (int i = 1; i < n; i++) {
            if (pAdj <= pp[i]) {
                double dp = pp[i] - pp[i - 1];
                return dp > 1e-6 ? sp[i - 1] + (pAdj - pp[i - 1]) / dp * (sp[i] - sp[i - 1]) : sp[i];
            }
        }
        return sp[n - 1];
    }

    private void clearStiction() {
        dobSticPos = 0.0;
        dobSticNeg = 0.0;
        stillPushT = 0.0;
        stillPushDir = 0.0;
    }

    private void resetSmith() {
        histHead = 0;
        histCount = 0;
        vHatDel = velocity;
        dobLoadPos = 0.0;
        dobLoadNeg = 0.0;
        uDelSteadyT = 0.0;
        uDelDir = 0.0;
        clearStiction();
        lastPredA = angle;
        lastPredV = velocity;
    }

    private void clearDebugTerms() {
        lastVBrake = 0.0;
        lastVRaw = 0.0;
        lastFF = 0.0;
        lastVelFb = 0.0;
        lastVelP = 0.0;
        lastVelI = 0.0;
        lastVelD = 0.0;
        lastBrakingCut = false;
    }

    /**
     * Rate-limit profileVel toward vRaw at accelDegS2 * dt when accelerating away from 0 or reversing,
     * while allowing immediate decrease when braking toward 0 (so braking is never delayed).
     */
    private void slewProfileVel(double vRaw, double dt, double vFloor) {
        double dvMax = Math.max(10.0, pAccel()) * dt;
        if (vRaw * profileVel >= 0.0 && Math.abs(vRaw) <= Math.abs(profileVel)) {
            profileVel = vRaw;
        } else if (vRaw * profileVel < 0.0) {
            double step = vFloor > 0.0 ? Math.min(Math.abs(vRaw), Math.max(dvMax, vFloor)) : Math.min(Math.abs(vRaw), dvMax);
            profileVel = Math.signum(vRaw) * step;
        } else {
            if (vFloor > 0.0 && Math.abs(profileVel) < vFloor && Math.abs(vRaw) >= vFloor) {
                profileVel = Math.signum(vRaw) * vFloor;
            }
            double delta = vRaw - profileVel;
            profileVel += Range.clip(delta, -dvMax, dvMax);
        }
    }

    /** Inner velocity loop: directional FF (+ optional DOB load) + velocity PID (P + anti-windup I + filtered D). */
    private double innerVelocityPower(double vCmd, double vMeas, boolean stillTarget, double dt, double loadPos, double loadNeg) {
        double revMax = pReverseBrakeMax();
        // Always check REAL encoder velocity for reverse-plugging protection (never slam reverse at +150 deg/s!)
        if (revMax <= 0.0 && Math.abs(velocity) > REST_VEL && vCmd * velocity < 0.0) {
            velIntegral = 0.0;
            lastFF = 0.0;
            lastVelFb = 0.0;
            lastVelP = 0.0;
            lastVelI = 0.0;
            lastVelD = 0.0;
            lastBrakingCut = true;
            return 0.0;
        }
        // Stopping at a still target: if spinning well above vCmd, cut FF to 0 so braking is immediate
        boolean brakingCut = pBrakeFfCut() && stillTarget && vCmd * vMeas > 0.0 && Math.abs(vMeas) > Math.abs(vCmd) + REST_VEL;
        double ff = brakingCut ? 0.0 : ffPower(vCmd);
        if (ff > 0.0) ff += loadPos;
        else if (ff < 0.0) ff -= loadNeg;
        double errV = vCmd - vMeas;
        double kp = Math.max(0.0, pVelKP());
        double ki = Math.max(0.0, pVelKI());
        double kd = Math.max(0.0, pVelKD());

        // Standstill / slow start on a still target:
        // Guarantee a small breakaway margin above kS without letting velKP*(vCmd - 0) blast past the CR speed cliff.
        if (!brakingCut && stillTarget && Math.abs(vCmd) > 1.0 && Math.abs(velocity) < 15.0) {
            double dir = Math.signum(vCmd);
            double ks = dir > 0.0 ? pKSPos() : pKSNeg();
            if (Math.abs(ff) < ks + 0.004) ff = dir * (ks + 0.004);
        }

        // Instant integral reset on direction reversal so there is zero windup lag
        if (vCmd * velIntegral < 0.0) velIntegral = 0.0;

        boolean suppressStandstillP = stillTarget && Math.abs(velocity) < 15.0 && Math.abs(vCmd) < 100.0 && vCmd * errV > 0.0;
        double pTerm = suppressStandstillP ? 0.0 : kp * errV;
        // Derivative-on-measurement (opposes sudden acceleration spikes without setpoint kick)
        double dTerm = kd > 0.0 ? Range.clip(-kd * filtAccel, -VEL_D_MAX, VEL_D_MAX) : 0.0;

        if (ki <= 0.0) {
            velIntegral = 0.0;
        } else if (brakingCut) {
            // Bleed integral quickly while braking so it never carries over into overshoot
            velIntegral *= Math.max(0.0, 1.0 - 8.0 * dt);
        } else if (dt > 0.0 && dt <= MAX_DT) {
            // Anti-windup: freeze I when the output is at/above the servo's saturation power (or maxPower) in the error's
            // direction, or when v_cmd is at the achievable top speed (maxVelDegS = 0.92 x measured top): more power
            // cannot make it faster there, so I would only wind up.
            double pre = ff + pTerm + velIntegral + dTerm;
            double sat = Math.min(pMaxPower(), pSatPower());
            boolean satSameDir = (pre >= sat && errV > 0.0) || (pre <= -sat && errV < 0.0);
            boolean atTopSpeed = Math.abs(vCmd) >= pMaxVel() - 1e-6 && vCmd * errV > 0.0;
            if (!satSameDir && !atTopSpeed) {
                velIntegral = Range.clip(velIntegral + ki * errV * dt, -VEL_I_MAX, VEL_I_MAX);
            }
        }

        double iTerm = velIntegral;
        double fb = pTerm + iTerm + dTerm;
        double u = ff + fb;
        boolean revClamp = Math.abs(velocity) > REST_VEL && u * velocity < 0.0;
        if (revClamp) u = revMax > 0.0 ? Math.signum(u) * Math.min(Math.abs(u), revMax) : 0.0;
        lastFF = ff;
        lastVelP = pTerm;
        lastVelI = iTerm;
        lastVelD = dTerm;
        lastVelFb = fb;
        lastBrakingCut = brakingCut || revClamp;
        return clipPower(u);
    }

    private double clipPower(double p) {
        double mp = pMaxPower();
        return Range.clip(p, -mp, mp);
    }

    public void clearLatch() {
        latched = false;
        cutOnce = false;
        retries = 0;
        pushSec = 0.0;
        restSec = 0.0;
    }

    /** Target velocity for the outer velocity sum: the caller's (fresh), else guessed from target changes. */
    private double feedVel() {
        return extVelSet && extVelAge.seconds() <= EXT_VEL_MAX_AGE ? extVel : targetVel;
    }

    /**
     * Directional power that holds velocity v (deg/s), using either the smooth rational saturation model
     * (kS + k * v / (Vsat - v)) or the piecewise linear lookup table (ffSpeeds / ffPowersPos / ffPowersNeg),
     * plus optional shooter-ON FF scaling when shooterRpm >= shooterRpmThreshold.
     */
    public double evalFfPower(double v) {
        return ffPower(v);
    }

    private double ffPower(double v) {
        double m = Math.abs(v);
        if (m < 1.0) return 0.0;
        boolean pos = v >= 0.0;
        double ks = pos ? pKSPos() : pKSNeg();
        double p;
        if (pFfModel() == FfModel.RATIONAL) {
            double v0 = Math.max(0.0, pos ? pFfMinVelPos() : pFfMinVelNeg());
            double vsat = pos ? pFfSatVelPos() : pFfSatVelNeg();
            double rk = pos ? pFfRatKPos() : pFfRatKNeg();
            if (vsat > Math.max(10.0, v0 + 5.0) && rk > 0.0) {
                double mSafe = Math.min(m, 0.96 * vsat);
                double excess = Math.max(0.0, mSafe - v0);
                p = ks + rk * excess / (vsat - mSafe);
            } else {
                p = tableFfPower(m, pos, ks);
            }
        } else {
            p = tableFfPower(m, pos, ks);
        }
        if (shooterActive()) {
            double sc = pos ? pShooterFfScalePos() : pShooterFfScaleNeg();
            // Scale only the dynamic power above breakaway kS so shooter-ON trims never starve power below kS
            if (sc > 0.5 && sc < 2.0 && p > ks) p = ks + (p - ks) * sc;
        }
        return Math.signum(v) * Math.min(pMaxPower(), Math.max(0.0, p));
    }

    private double tableFfPower(double m, boolean pos, double ks) {
        double[] sp = pos ? pFfSpeedsPos() : pFfSpeedsNeg();
        double[] pp = pos ? pFfPowersPos() : pFfPowersNeg();
        int n = Math.min(sp.length, pp.length);
        if (n < 1) return ks;
        if (m < sp[0] && sp[0] > 1e-6) return ks + (m / sp[0]) * (pp[0] - ks);
        return interpExtrap(sp, pp, n, m);
    }

    /** xs ascending; linear between points, linearly extrapolated above xs[n-1] (non-negative slope). */
    static double interpExtrap(double[] xs, double[] ys, int n, double x) {
        if (n <= 0) return 0.0;
        if (n == 1 || x <= xs[0]) return ys[0];
        for (int i = 1; i < n; i++) {
            if (x <= xs[i]) {
                double dx = xs[i] - xs[i - 1];
                return dx > 1e-6 ? ys[i - 1] + (x - xs[i - 1]) / dx * (ys[i] - ys[i - 1]) : ys[i];
            }
        }
        double dx = xs[n - 1] - xs[n - 2];
        double slope = dx > 1e-6 ? Math.max(0.0, (ys[n - 1] - ys[n - 2]) / dx) : 0.0;
        return ys[n - 1] + slope * (x - xs[n - 1]);
    }

    // ---- active parameters (TestParams override, then shooter-ON override when spinning, else static setting)
    public boolean shooterActive() {
        return shooterRpm >= shooterRpmThreshold;
    }

    private double pMaxPower() {
        TestParams tp = testParams;
        double v = tp != null && !Double.isNaN(tp.maxPower) ? tp.maxPower : maxPower;
        return Range.clip(v, 0.0, 1.0);
    }

    private double pMaxVel() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.maxVelDegS) ? tp.maxVelDegS : maxVelDegS;
    }

    private double pSatPower() {
        TestParams tp = testParams;
        double v = tp != null && !Double.isNaN(tp.satPower) ? tp.satPower : satPower;
        return v > 0.05 ? Range.clip(v, 0.05, 1.0) : 1.0;
    }

    private double pAccel() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.accelDegS2) ? tp.accelDegS2 : accelDegS2;
    }

    private double pDecel() {
        TestParams tp = testParams;
        if (shooterActive()) {
            double sh = tp != null && !Double.isNaN(tp.shooterDecelDegS2) ? tp.shooterDecelDegS2 : shooterDecelDegS2;
            if (sh > 0.0) return sh;
        }
        return tp != null && !Double.isNaN(tp.decelDegS2) ? tp.decelDegS2 : decelDegS2;
    }

    private double pDeadTime() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.deadTimeSec) ? tp.deadTimeSec : deadTimeSec;
    }

    private double pPosKP() {
        TestParams tp = testParams;
        if (shooterActive()) {
            double sh = tp != null && !Double.isNaN(tp.shooterPosKP) ? tp.shooterPosKP : shooterPosKP;
            if (sh >= 0.0) return sh;
        }
        return tp != null && !Double.isNaN(tp.posKP) ? tp.posKP : posKP;
    }

    private double pVelKP() {
        TestParams tp = testParams;
        if (shooterActive()) {
            double sh = tp != null && !Double.isNaN(tp.shooterVelKP) ? tp.shooterVelKP : shooterVelKP;
            if (sh >= 0.0) return sh;
        }
        return tp != null && !Double.isNaN(tp.velKP) ? tp.velKP : velKP;
    }

    private double pVelKI() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.velKI) ? tp.velKI : velKI;
    }

    private double pVelKD() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.velKD) ? tp.velKD : velKD;
    }

    private double pApproachVMin() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.approachVMinDegS) ? tp.approachVMinDegS : approachVMinDegS;
    }

    private boolean pCoastCut() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.coastCut) ? tp.coastCut > 0.5 : coastCut;
    }

    private double pCoastSec() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.coastSec) ? tp.coastSec : coastSec;
    }

    private ControlMode pControlMode() {
        TestParams tp = testParams;
        return tp != null && tp.controlMode != null ? tp.controlMode : (controlMode != null ? controlMode : ControlMode.SMITH_DOB);
    }

    private double pSmithDelay() {
        TestParams tp = testParams;
        double v = tp != null && !Double.isNaN(tp.smithDelaySec) ? tp.smithDelaySec : smithDelaySec;
        return Range.clip(v, 0.0, 0.20);
    }

    private double pSmithTauAcc() {
        TestParams tp = testParams;
        double v = tp != null && !Double.isNaN(tp.smithTauAccSec) ? tp.smithTauAccSec : smithTauAccSec;
        return Range.clip(v, 0.005, 0.25);
    }

    private double pSmithTauBrake() {
        TestParams tp = testParams;
        double v = tp != null && !Double.isNaN(tp.smithTauBrakeSec) ? tp.smithTauBrakeSec : smithTauBrakeSec;
        return Range.clip(v, 0.005, 0.20);
    }

    private double pSmithDobGain() {
        TestParams tp = testParams;
        double v = tp != null && !Double.isNaN(tp.smithDobGain) ? tp.smithDobGain : smithDobGain;
        return Range.clip(v, 0.0, 2.0);
    }

    private double pSlowWait() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.slowTargetWaitVMin) ? tp.slowTargetWaitVMin : slowTargetWaitVMin;
    }

    private double pHoldEnter() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.holdEnterFrac) ? tp.holdEnterFrac : holdEnterFrac;
    }

    private double pHoldExit() {
        TestParams tp = testParams;
        double x = tp != null && !Double.isNaN(tp.holdExitFrac) ? tp.holdExitFrac : holdExitFrac;
        return Math.max(x, pHoldEnter());
    }

    private double pReverseBrakeMax() {
        TestParams tp = testParams;
        return Range.clip(tp != null && !Double.isNaN(tp.reverseBrakeMax) ? tp.reverseBrakeMax : reverseBrakeMax, 0.0, 0.3);
    }

    private boolean pBrakeFfCut() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.brakeFfCut) ? tp.brakeFfCut > 0.5 : brakeFfCut;
    }

    private double tol() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.toleranceDeg) ? tp.toleranceDeg : toleranceDeg;
    }

    private double pKSPos() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.kSPos) ? tp.kSPos : kSPos;
    }

    private double pKSNeg() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.kSNeg) ? tp.kSNeg : kSNeg;
    }

    private FfModel pFfModel() {
        TestParams tp = testParams;
        return tp != null && tp.ffModel != null ? tp.ffModel : (ffModel != null ? ffModel : FfModel.TABLE);
    }

    private double[] pFfSpeedsPos() {
        TestParams tp = testParams;
        if (tp != null && tp.ffSpeedsPos != null && tp.ffSpeedsPos.length > 0) return tp.ffSpeedsPos;
        if (tp != null && tp.ffSpeeds != null && tp.ffSpeeds.length > 0) return tp.ffSpeeds;
        return (ffSpeedsPos != null && ffSpeedsPos.length > 0) ? ffSpeedsPos : ffSpeeds;
    }

    private double[] pFfSpeedsNeg() {
        TestParams tp = testParams;
        if (tp != null && tp.ffSpeedsNeg != null && tp.ffSpeedsNeg.length > 0) return tp.ffSpeedsNeg;
        if (tp != null && tp.ffSpeeds != null && tp.ffSpeeds.length > 0) return tp.ffSpeeds;
        return (ffSpeedsNeg != null && ffSpeedsNeg.length > 0) ? ffSpeedsNeg : ffSpeeds;
    }

    private double[] pFfPowersPos() {
        TestParams tp = testParams;
        return tp != null && tp.ffPowersPos != null ? tp.ffPowersPos : ffPowersPos;
    }

    private double[] pFfPowersNeg() {
        TestParams tp = testParams;
        return tp != null && tp.ffPowersNeg != null ? tp.ffPowersNeg : ffPowersNeg;
    }

    private double pFfMinVelPos() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.ffMinVelPos) ? tp.ffMinVelPos : ffMinVelPos;
    }

    private double pFfSatVelPos() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.ffSatVelPos) ? tp.ffSatVelPos : ffSatVelPos;
    }

    private double pFfRatKPos() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.ffRatKPos) ? tp.ffRatKPos : ffRatKPos;
    }

    private double pFfMinVelNeg() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.ffMinVelNeg) ? tp.ffMinVelNeg : ffMinVelNeg;
    }

    private double pFfSatVelNeg() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.ffSatVelNeg) ? tp.ffSatVelNeg : ffSatVelNeg;
    }

    private double pFfRatKNeg() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.ffRatKNeg) ? tp.ffRatKNeg : ffRatKNeg;
    }

    private double pShooterFfScalePos() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.shooterFfScalePos) ? tp.shooterFfScalePos : shooterFfScalePos;
    }

    private double pShooterFfScaleNeg() {
        TestParams tp = testParams;
        return tp != null && !Double.isNaN(tp.shooterFfScaleNeg) ? tp.shooterFfScaleNeg : shooterFfScaleNeg;
    }

    // ================================================================== magnetic switch homing
    /**
     * Legacy helper kept for backward compatibility (clears stall latch only, never moves the turret).
     * Motorized magnetic-switch homing must be started explicitly via {@link #startHoming()}.
     * @return always false
     */
    public boolean home(boolean apply) {
        clearLatch();
        return false;
    }

    /**
     * Start continuous-velocity (~85 deg/s) bidirectional magnetic-switch homing.
     * Never call during INIT (rule G304.H). Returns false and sets FAILED ("SWITCH YOK") if the switch is absent.
     */
    public boolean startHoming() {
        if (!sw.present()) {
            homingState = HomingState.FAILED;
            homingStatus = "HATA: SWITCH YOK";
            lastHomingShiftDeg = Double.NaN;
            lastHomingUpEdgeDeg = Double.NaN;
            lastHomingDownEdgeDeg = Double.NaN;
            homingFinishPending = false;
            homingSeq++;
            RobotLog.ww("TARET", "HOMING REJECTED: switch not in hardwareMap");
            return false;
        }
        if (!started) onStart();
        clearLatch();
        homingState = HomingState.PREP;
        homingStatus = "PREP";
        homeTotalSec = 0.0;
        homePhaseSec = 0.0;
        homePauseRemSec = 0.0;
        homeNextAfterPause = HomingState.IDLE;
        homeStartDeg = readAngle();
        homeClearedSwitch = false;
        homeClearOffDeg = 0.0;
        homeStallSec = 0.0;
        homeEdgeUpDeg = Double.NaN;
        homeEdgeDownDeg = Double.NaN;
        homeBoost = 0.0;
        lastHomeOut = 0.0;
        homeRefineRetries = 0;
        lastHomingShiftDeg = Double.NaN;
        lastHomingUpEdgeDeg = Double.NaN;
        lastHomingDownEdgeDeg = Double.NaN;
        homingFinishPending = false;
        swPrev = sw.poll();
        profileVel = velocity;
        velIntegral = 0.0;
        clearStiction();
        holding = false;
        onTargetLoops = 0;
        manualMask = ServoMask.BOTH;
        RobotLog.ii("TARET", String.format(Locale.US, "HOMING START: ang=%.1f sw=%b", homeStartDeg, swPrev));
        return true;
    }

    /** Immediately stop homing and cut turret power. */
    public void cancelHoming(String reason) {
        if (isHoming()) {
            homingState = HomingState.IDLE;
            homingStatus = (reason != null && !reason.isEmpty()) ? ("IPTAL: " + reason) : "IPTAL";
            homePauseRemSec = 0.0;
            homeStallSec = 0.0;
            homeBoost = 0.0;
            lastHomeOut = 0.0;
            homeRefineRetries = 0;
            homingFinishPending = false;
            profileVel = 0.0;
            velIntegral = 0.0;
            clearStiction();
            holding = false;
            outMode = Mode.OFF;
            cmd = Cmd.OFF;
            writePower(0.0);
            RobotLog.ii("TARET", "HOMING CANCEL: " + homingStatus);
        }
    }

    public boolean isHoming() {
        return homingState != HomingState.IDLE
                && homingState != HomingState.DONE
                && homingState != HomingState.FAILED;
    }

    public HomingState homingState() { return homingState; }

    public String homingStatus() { return homingStatus; }

    public double lastHomingShiftDeg() { return lastHomingShiftDeg; }

    public double lastHomingUpEdgeDeg() { return lastHomingUpEdgeDeg; }

    public double lastHomingDownEdgeDeg() { return lastHomingDownEdgeDeg; }

    /** One-shot flag set when an active homing run finishes (DONE or FAILED). */
    public boolean consumeHomingFinished() {
        if (!homingFinishPending) return false;
        homingFinishPending = false;
        return true;
    }

    public int homingSeq() { return homingSeq; }

    /** True if the magnetic switch is configured in the hardwareMap. */
    public boolean switchPresent() { return sw.present(); }

    private void enterHomingPhase(HomingState next, double curAng) {
        boolean sameDir = (homingState == HomingState.SEEK_POS && next == HomingState.CLEAR_POS)
                || (homingState == HomingState.SEEK_NEG && next == HomingState.CLEAR_NEG)
                || (homingState == HomingState.REFINE_NEG && next == HomingState.CLEAR_NEG)
                || (homingState == HomingState.REFINE_POS && next == HomingState.CLEAR_POS);
        homingState = next;
        homePhaseSec = 0.0;
        homeStartDeg = curAng;
        homeClearedSwitch = false;
        homeClearOffDeg = curAng;
        homeStallSec = 0.0;
        if (!sameDir) {
            homeBoost = 0.0;
            lastHomeOut = 0.0;
        }
        homingStatus = homingPhaseLabel(next);
    }

    private void scheduleHomingPause(HomingState nextAfterPause) {
        homePauseRemSec = HOME_PAUSE_SEC;
        homeNextAfterPause = nextAfterPause;
        homePhaseSec = 0.0;
        homeStallSec = 0.0;
        homeBoost = 0.0;
        lastHomeOut = 0.0;
        homingStatus = "DURAKLA -> " + homingPhaseLabel(nextAfterPause);
    }

    private static String homingPhaseLabel(HomingState st) {
        switch (st) {
            case PREP: return "PREP";
            case LEAVE: return "LEAVE -";
            case SEEK_POS: return "SEEK +";
            case CLEAR_POS: return "CLEAR +";
            case REFINE_NEG: return "REFINE -";
            case SEEK_NEG: return "SEEK -";
            case CLEAR_NEG: return "CLEAR -";
            case REFINE_POS: return "REFINE +";
            case DONE: return "OK";
            case FAILED: return "HATA";
            case IDLE:
            default: return "IDLE";
        }
    }

    private void finishHomingSuccess(double upEdge, double downEdge) {
        double shiftDeg = 0.5 * ((TurretSwitch.UP_ON_DEG - upEdge) + (TurretSwitch.DOWN_ON_DEG - downEdge));
        shiftZero(shiftDeg);
        angle = readAngle();
        zeroCarried = false;
        zeroSource = "HOME_SW";
        clearLatch();
        lastHomingShiftDeg = shiftDeg;
        lastHomingUpEdgeDeg = upEdge;
        lastHomingDownEdgeDeg = downEdge;
        homingState = HomingState.DONE;
        homingStatus = String.format(Locale.US, "OK d=%+.1f deg", shiftDeg);
        homingFinishPending = true;
        homingSeq++;
        homePauseRemSec = 0.0;
        homeStallSec = 0.0;
        homeBoost = 0.0;
        lastHomeOut = 0.0;
        homeRefineRetries = 0;
        profileVel = 0.0;
        velIntegral = 0.0;
        clearStiction();
        holding = false;
        clearDebugTerms();
        outMode = Mode.OFF;
        cmd = Cmd.OFF;
        RobotLog.ii("TARET", String.format(Locale.US, "HOMING DONE: up=%.2f down=%.2f shift=%+.2f deg -> ang=%.1f",
                upEdge, downEdge, shiftDeg, angle));
    }

    private void failHoming(String reason) {
        homingState = HomingState.FAILED;
        homingStatus = "HATA: " + reason;
        homePauseRemSec = 0.0;
        homeStallSec = 0.0;
        homeBoost = 0.0;
        lastHomeOut = 0.0;
        homeRefineRetries = 0;
        homingFinishPending = true;
        homingSeq++;
        profileVel = 0.0;
        velIntegral = 0.0;
        clearStiction();
        holding = false;
        clearDebugTerms();
        outMode = Mode.OFF;
        cmd = Cmd.OFF;
        RobotLog.ww("TARET", "HOMING FAILED: " + reason + String.format(Locale.US, " (ang=%.1f)", angle));
    }

    /** Advances magnetic-switch homing by one fresh loop; returns capped servo power. */
    private double stepHoming(double prevAngle, double a, double dt, boolean swOn, boolean swRisingEdge) {
        homeTotalSec += dt;
        if (homeTotalSec >= HOME_TIMEOUT_SEC) {
            failHoming("ZAMAN ASIMI");
            return 0.0;
        }
        if (homePauseRemSec > 0.0) {
            homePauseRemSec -= dt;
            if (homePauseRemSec <= 0.0) {
                homePauseRemSec = 0.0;
                enterHomingPhase(homeNextAfterPause, a);
            }
            return homingVelocityPower(0.0, dt);
        }

        homePhaseSec += dt;
        double vTarget = 0.0;
        switch (homingState) {
            case PREP:
                homingStatus = "PREP";
                if (homePhaseSec >= HOME_PREP_SEC) {
                    enterHomingPhase(swOn ? HomingState.LEAVE : HomingState.SEEK_POS, a);
                }
                return homingVelocityPower(0.0, dt);

            case LEAVE:
                if (!homeClearedSwitch && !swOn) {
                    homeClearedSwitch = true;
                    homeClearOffDeg = a;
                }
                if (homeClearedSwitch && (homeClearOffDeg - a) >= HOME_CLEAR_EXTRA_DEG) {
                    scheduleHomingPause(HomingState.SEEK_POS);
                    return homingVelocityPower(0.0, dt);
                }
                if (Math.abs(a - homeStartDeg) >= HOME_CLEAR_MAX_DEG || homeStallSec >= HOME_STALL_SEC) {
                    failHoming("LEAVE STALL");
                    return 0.0;
                }
                vTarget = -HOME_VEL_DEG_S;
                break;

            case SEEK_POS:
                if (swRisingEdge && velocity > HOME_MIN_EDGE_VEL_DEG_S) {
                    homeEdgeUpDeg = 0.5 * (prevAngle + a);
                    enterHomingPhase(HomingState.CLEAR_POS, a);
                    vTarget = HOME_VEL_DEG_S;
                    break;
                }
                if (swOn) {
                    // Rising edge missed (low velocity or !fresh skip): clear + and finish both edges via refine
                    homeEdgeUpDeg = Double.NaN;
                    enterHomingPhase(HomingState.CLEAR_POS, a);
                    vTarget = HOME_VEL_DEG_S;
                    break;
                }
                if ((a - homeStartDeg) >= HOME_SEEK_POS_MAX_DEG || homeStallSec >= HOME_STALL_SEC) {
                    scheduleHomingPause(HomingState.SEEK_NEG);
                    return homingVelocityPower(0.0, dt);
                }
                vTarget = HOME_VEL_DEG_S;
                break;

            case CLEAR_POS:
                if (!homeClearedSwitch && !swOn) {
                    homeClearedSwitch = true;
                    homeClearOffDeg = a;
                }
                if (homeClearedSwitch && (a - homeClearOffDeg) >= HOME_CLEAR_EXTRA_DEG) {
                    scheduleHomingPause(HomingState.REFINE_NEG);
                    return homingVelocityPower(0.0, dt);
                }
                if (Math.abs(a - homeStartDeg) >= HOME_CLEAR_MAX_DEG || homeStallSec >= HOME_STALL_SEC) {
                    failHoming("CLEAR + STALL");
                    return 0.0;
                }
                vTarget = HOME_VEL_DEG_S;
                break;

            case REFINE_NEG:
                if (swRisingEdge && velocity < -HOME_MIN_EDGE_VEL_DEG_S) {
                    homeEdgeDownDeg = 0.5 * (prevAngle + a);
                    if (!Double.isNaN(homeEdgeUpDeg)) {
                        finishHomingSuccess(homeEdgeUpDeg, homeEdgeDownDeg);
                        return 0.0;
                    }
                    if (homeRefineRetries < 1) {
                        homeRefineRetries++;
                        enterHomingPhase(HomingState.CLEAR_NEG, a);
                        vTarget = -HOME_VEL_DEG_S;
                        break;
                    }
                    failHoming("REFINE - TEKRAR");
                    return 0.0;
                }
                if (Math.abs(a - homeStartDeg) >= HOME_REFINE_MAX_DEG || homeStallSec >= HOME_STALL_SEC) {
                    failHoming("REFINE - BULUNAMADI");
                    return 0.0;
                }
                vTarget = -HOME_VEL_DEG_S;
                break;

            case SEEK_NEG:
                if (swRisingEdge && velocity < -HOME_MIN_EDGE_VEL_DEG_S) {
                    homeEdgeDownDeg = 0.5 * (prevAngle + a);
                    enterHomingPhase(HomingState.CLEAR_NEG, a);
                    vTarget = -HOME_VEL_DEG_S;
                    break;
                }
                if (swOn) {
                    // Rising edge missed (low velocity or !fresh skip): clear - and finish both edges via refine
                    homeEdgeDownDeg = Double.NaN;
                    enterHomingPhase(HomingState.CLEAR_NEG, a);
                    vTarget = -HOME_VEL_DEG_S;
                    break;
                }
                if ((homeStartDeg - a) >= HOME_SEEK_NEG_MAX_DEG || homeStallSec >= HOME_STALL_SEC) {
                    failHoming("SWITCH BULUNAMADI");
                    return 0.0;
                }
                vTarget = -HOME_VEL_DEG_S;
                break;

            case CLEAR_NEG:
                if (!homeClearedSwitch && !swOn) {
                    homeClearedSwitch = true;
                    homeClearOffDeg = a;
                }
                if (homeClearedSwitch && (homeClearOffDeg - a) >= HOME_CLEAR_EXTRA_DEG) {
                    scheduleHomingPause(HomingState.REFINE_POS);
                    return homingVelocityPower(0.0, dt);
                }
                if (Math.abs(a - homeStartDeg) >= HOME_CLEAR_MAX_DEG || homeStallSec >= HOME_STALL_SEC) {
                    failHoming("CLEAR - STALL");
                    return 0.0;
                }
                vTarget = -HOME_VEL_DEG_S;
                break;

            case REFINE_POS:
                if (swRisingEdge && velocity > HOME_MIN_EDGE_VEL_DEG_S) {
                    homeEdgeUpDeg = 0.5 * (prevAngle + a);
                    if (!Double.isNaN(homeEdgeDownDeg)) {
                        finishHomingSuccess(homeEdgeUpDeg, homeEdgeDownDeg);
                        return 0.0;
                    }
                    if (homeRefineRetries < 1) {
                        homeRefineRetries++;
                        enterHomingPhase(HomingState.CLEAR_POS, a);
                        vTarget = HOME_VEL_DEG_S;
                        break;
                    }
                    failHoming("REFINE + TEKRAR");
                    return 0.0;
                }
                if (Math.abs(a - homeStartDeg) >= HOME_REFINE_MAX_DEG || homeStallSec >= HOME_STALL_SEC) {
                    failHoming("REFINE + BULUNAMADI");
                    return 0.0;
                }
                vTarget = HOME_VEL_DEG_S;
                break;

            default:
                return homingVelocityPower(0.0, dt);
        }

        // Realistic soft stall detection: skip initial startup/dead-time grace window and require
        // meaningful torque above breakaway (kS + 0.06) before accumulating stall time.
        double ks = vTarget > 0.0 ? pKSPos() : pKSNeg();
        if (homePhaseSec >= HOME_STALL_GRACE_SEC
                && Math.abs(lastHomeOut) >= ks + 0.06
                && Math.abs(velocity) < HOME_STALL_VEL_DEG_S) {
            homeStallSec += dt;
        } else {
            homeStallSec = 0.0;
        }
        return homingVelocityPower(vTarget, dt);
    }

    /** Continuous smooth velocity command for homing (never pulses below kS; hard-capped to HOME_MAX_POWER). */
    private double homingVelocityPower(double vTarget, double dt) {
        if (Math.abs(vTarget) < 1.0) {
            profileVel = 0.0;
            velIntegral = 0.0;
            homeBoost = 0.0;
            lastHomeOut = 0.0;
            clearDebugTerms();
            outMode = Mode.HOLD;
            return 0.0;
        }
        double dir = Math.signum(vTarget);
        slewProfileVel(vTarget, dt, 50.0);
        if (Math.abs(velocity) > REST_VEL && dir * velocity < 0.0) {
            homeBoost = 0.0;
            lastHomeOut = 0.0;
            clearDebugTerms();
            outMode = Mode.CASCADE;
            return 0.0;
        }
        double ff = ffPower(profileVel);
        double errV = vTarget - velocity;
        double kp = Math.max(0.0, pVelKP());
        double pTerm = kp * (profileVel - velocity);
        double ks = dir > 0.0 ? pKSPos() : pKSNeg();
        double maxMag = Math.min(HOME_MAX_POWER, pMaxPower());
        double minMag = Math.min(maxMag, Math.abs(velocity) < 0.7 * HOME_VEL_DEG_S ? ks + 0.020 : ks + 0.003);
        double preMag = dir * (ff + pTerm + homeBoost);
        boolean satHi = preMag >= maxMag && dir * errV > 0.0;
        boolean satLo = preMag <= minMag && dir * errV < 0.0;
        if (!satHi && !satLo) {
            homeBoost = Range.clip(homeBoost + 0.0035 * errV * dt, -0.24, 0.24);
        }
        double u = ff + pTerm + homeBoost;
        double mag = Range.clip(dir * u, minMag, maxMag);
        double out = dir * mag;
        lastHomeOut = out;
        lastVBrake = 0.0;
        lastVRaw = vTarget;
        lastFF = ff;
        lastVelP = pTerm;
        lastVelI = homeBoost;
        lastVelD = 0.0;
        lastVelFb = pTerm + homeBoost;
        lastBrakingCut = false;
        outMode = Mode.CASCADE;
        return out;
    }

    /** Homing state line (telemetry). */
    public String homeLine() {
        if (isHoming()) return "HOMING: " + homingStatus;
        if (homingState == HomingState.DONE) {
            return String.format(Locale.US, "HOMED (%s, d=%+.1f deg)", zeroSource, lastHomingShiftDeg);
        }
        if (homingState == HomingState.FAILED) return "HOME FAIL: " + homingStatus;
        return "idle: zero=" + zeroSource + " (Y+LB 1s homing)";
    }

    // ================================================================== hardware
    private void writePower(double p) {
        ServoMask mask = (outMode == Mode.MANUAL && p != 0.0) ? manualMask : ServoMask.BOTH;
        power = p;
        if (!Double.isNaN(lastWritten) && mask == lastWrittenMask && Math.abs(p - lastWritten) < 4e-4) return; // < 0.4 us (allows 0.001 / ~1 us fine steps)
        lastWritten = p;
        lastWrittenMask = mask;
        double s1 = servosReversed ? -p : p;
        double s2 = servo2Reversed ? -s1 : s1;
        servo1.setPower(mask == ServoMask.SERVO2 ? 0.0 : s1);
        servo2.setPower(mask == ServoMask.SERVO1 ? 0.0 : s2);
    }

    private double readAngle() {
        double sign = encoderReversed ? -1.0 : 1.0;
        return sign * (encoder.getCurrentPosition() - zeroTicks) / ticksPerDeg;
    }

    // ================================================================== read
    /** Current angle (from the encoder; correct in INIT even without update). */
    public double angleDeg() { return readAngle(); }
    public double targetDeg() { return targetDeg; }
    public double errorDeg() { return targetDeg - readAngle(); }
    public double velocityDegPerSec() { return velocity; }
    /** Slew-limited desired velocity v_cmd from the outer loop (deg/s). */
    public double commandedVelDegPerSec() { return profileVel; }
    /** Dead-time-aware braking curve velocity limit (signed, deg/s). */
    public double vBrakeDegPerSec() { return lastVBrake; }
    /** Pre-slew outer loop desired velocity fv + vApproach (deg/s). */
    public double vRawDegPerSec() { return lastVRaw; }
    public double power() { return power; }
    /** Feedforward power component of the last loop. */
    public double ffPowerLast() { return lastFF; }
    /** Velocity feedback power component of the last loop (P + I + D). */
    public double velFeedbackPower() { return lastVelFb; }
    /** Inner velocity P power term of the last loop. */
    public double velPPower() { return lastVelP; }
    /** Inner velocity I power term of the last loop. */
    public double velIPower() { return lastVelI; }
    /** Inner velocity D power term of the last loop. */
    public double velDPower() { return lastVelD; }
    /** True when reverse-plugging guard or overspeed braking cut power on the last loop. */
    public boolean brakingCutLast() { return lastBrakingCut; }
    /** True when latched inside the settling deadband (power 0). */
    public boolean isHolding() { return holding; }
    /** How the last update() made its power (run file turret_mode, TARET line). */
    public Mode mode() { return outMode; }
    /** Last switch ON edge read more than 20 deg from its calibration (reading - calibration, deg); NaN = none since the zero. */
    public double zeroSuspectDeg() { return zeroSuspectDeg; }
    /** Power cut by the stall guard (1 s rest or latched). */
    public boolean isStalled() { return restSec > 0.0 || latched; }
    /** Stall guard latched off after repeated zero-motion cuts. */
    public boolean isLatched() { return latched; }
    /** Target velocity used by the outer loop (telemetry / log), deg/s. */
    public double targetVelDegPerSec() { return feedVel(); }
    /** Bounded inner velocity integral power (logged by Robot TARET line / RunFile). */
    public double integralPower() { return lastVelI; }

    /** Active position control mode (SMITH_DOB / SMITH / CASCADE). */
    public ControlMode controlMode() { return pControlMode(); }

    /** On target and still relative to the target (shot gate). False while homing, waiting at the window end (aimDeg) and while latched. */
    public boolean atTarget() {
        return !isHoming() && !edgeHold && !latched && onTargetLoops >= AT_TARGET_LOOPS;
    }

    /** Motion shot gate helper: within tolDeg and still relative to the target (leaves atTarget() / HOLD deadband untouched). */
    public boolean isMotionAimedWithin(double tolDeg) {
        return !isHoming() && cmd == Cmd.POSITION && !edgeHold && !latched
                && Math.abs(targetDeg - angle) <= tolDeg
                && Math.abs(velocity - feedVel()) < AT_TARGET_MAX_VEL;
    }

    /** Controller parameters in use (telemetry). */
    public String gainLine() {
        return String.format(Locale.US, "%s %s%s vMax %.0f  acc %.0f  dec %.0f  L %.0fms  posKP %.1f  vPID %.4f/%.4f  kS+ %.3f  kS- %.3f",
                pControlMode().name(),
                pFfModel() == FfModel.RATIONAL ? "RAT" : "TBL",
                shooterActive() ? "[SH]" : "",
                pMaxVel(), pAccel(), pDecel(), 1000.0 * pSmithDelay(), pPosKP(), pVelKP(), pVelKI(), pKSPos(), pKSNeg());
    }

    /** Switch state (telemetry; shown on the TeleOp screen). Starts with the latch warning if latched. */
    public String switchLine() {
        String l = stopUnset() ? "!! TURRET OFF: initAt STOP but stopDeg not set | "
                : latched ? "!! TURRET OFF: not turning under power (encoder/jam/stop). Retries on a new aim >= 5 deg, or gp2 BACK 3 s basili tut | " : "";
        if (switchMode == SwitchMode.OFF) return l + "Switch: off";
        return l + (!sw.present() ? "Switch: not in config" : sw.active() ? "Switch: ACTIVE" : "Switch: -");
    }

    /** Raw switch state (readable in INIT too). */
    public boolean switchActive() { return sw.poll(); }

    /** Switch state from the last update() (no read; for the run file). */
    public boolean switchActiveLast() { return sw.active(); }

    public static double wrap180(double deg) {
        double d = deg % 360.0;
        if (d > 180.0) d -= 360.0;
        if (d < -180.0) d += 360.0;
        return d;
    }
}
