package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.CodeOnly;
import org.firstinspires.ftc.teamcode.config.Doc;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

/**
 * Shooter: iki goBILDA 6000 rpm Yellow Jacket (shooter1, shooter2), GT2 kayisla birbirine bagli.
 * Mekanik olarak bagli oldugu icin iki motora AYNI guc verilir, tek hiz dongusu var.
 * Hiz shooter1 portundaki enkoderden okunur. Tablo ve ayarlar Rhino teker RPM'i ile.
 *
 * guc = (kS*isaret + kV*hedefRPM) * [ffVoltageComp ? nominalVoltage/clamp(V,9,14) : 1] + kP*hata + kI*integral + dTerm
 *
 * 14 Dec (Tuna): fast 50 ms raw FF-only voltage compensation (ffVoltageComp = true, clamped 9-14 V, PI untouched).
 * Chosen over LPF/250 ms polling/full-comp after 8-method x 5-scenario simulation (see tools/shooter_tune/VOLTAGE_COMP.md).
 */
@Configurable
public class Shooter {
    // --- Yon (ShooterTuner'da kucuk gucle kontrol et: ikisi ayni yone cekmeli) ---
    @Doc(value = "1. kumanda B: surekli devir (rpm). 11 Aralik: tek devir; 2. kumandadaki 500 rpm (idleLowRpm) kaldirildi")
    public static double idleHighRpm = 1000;
    @Doc(value = "shooter1 ters", spin = "shooter1", expect = "shooter1 tek basina tekerleri top CIKIS yonunde cevirir")
    @CodeOnly public static boolean motor1Reversed = false;
    @Doc(value = "shooter2 ters", spin = "shooter2", expect = "shooter2 tek basina tekerleri top CIKIS yonunde cevirir")
    @CodeOnly public static boolean motor2Reversed = true;
    /** Top cikis yonunde donerken RPM negatif okunuyorsa true yap. */
    @Doc(value = "Shooter enkoderi ters", spin = "shooter", expect = "Shooter top cikis yonunde donerken shooter.rpm POZITIF", live = "shooter.rpm")
    @CodeOnly public static boolean encoderReversed = false;
    @Doc(value = "Enkoder mili tur basina tick (Yellow Jacket 28, Studica Cypher MAX 2048)", advanced = true)
    @CodeOnly public static double ticksPerRev = 2048.0; // Studica Cypher MAX on the wheel (12 Dec)
    /** Legacy settings key. Wheel rotations per encoder-shaft rotation. */
    @Doc(value = "Teker turu / enkoder mili turu. Motor enkoderi 0,667; teker 27T ile enkoder 35T surerse 35/27", advanced = true)
    @CodeOnly public static double wheelPerMotor = 35.0 / 27.0; // wheel 27T drives the encoder 35T (12 Dec)

    // --- Kontrol (ShooterTuner ile bul) ---
    /** Defaults = 15 Dec 2026 FSA State Predictor + Quad-P (FSA_QUAD25: calm near target, full 1.0 on ball drop).
     *  Validated on live 4-ball bursts (9.2-12.5 V) and high-power pulse ID (L=0.051 s, b0=3350 rpm/(u*s)).
     *  Setting deadTimeSec = 0 & kQ = 0 reverts cleanly to plain PI. */
    @Doc(value = "Statik guc (tekerleri dondurmeye baslayan guc)")
    public static double kS = 0.24063874194459206;
    /** Guc / RPM. Bossta 6000 rpm @ 12 V -> 1/6000 = 0,000167 (yuklu sistemde daha buyuk cikar). */
    @Doc(value = "RPM basina guc (ileri besleme)", unit = "guc/rpm")
    public static double kV = 2.9711744490573975E-4;
    @Doc(value = "Normal RPM tutma: RPM hatasi basina guc", unit = "guc/rpm")
    public static double kP = 0.0023588382721509656;
    @Doc(value = "Kuadratik hata kazanci: kQ * err * |err| (hedefte sakin, buyuk hatada tam guc; 0 = kapali)", unit = "guc/rpm^2", advanced = true)
    public static double kQ = 4.65091697056181E-4;
    @Doc(value = "Predictive Bang-Bang bandi: |err| > bangBandRpm iken 1.0/0.0, iceride lineer PI (0 = kapali)", unit = "rpm", advanced = true)
    public static double bangBandRpm = 0.0;
    @Doc(value = "Olcum turevi (0 = saf PI; hedef sicramasinda vuruntu yapmadan overshoot sonumler)", unit = "guc/(rpm/s)")
    public static double kD = 0.0;
    private static final double D_TAU_SEC = 0.06;
    private static final double D_MAX_POWER = 0.25;
    @CodeOnly @Doc(value = "Top beslenirken devir dusunce kullanilan P (normal kP'nin altina dusmez; 0 = kapali)", unit = "guc/rpm")
    public static double shotRecoveryKP = 0.0;
    @CodeOnly @Doc(value = "Besleme sirasinda hizli RPM dususunde ek guc (0 = kapali, en cok 0,15)")
    public static double shotBoostPower = 0.0;
    private static final double SHOT_DROP_RPM = 35.0;
    private static final double SHOT_RECOVERED_RPM = 20.0;
    private static final double SHOT_SETTLE_SEC = 0.060;
    private static final long FEED_LINGER_NS = 400_000_000L;
    private static final long MAX_RECOVERY_NS = 600_000_000L;
    private static final double BOOST_SLOPE_SEC = 0.035;
    // 12 Dec logs at 1250 rpm: idle noise std 14 rpm, single-loop jumps up to 25-50 rpm; a ball drops ~140 rpm in 70-90 ms.
    // 16 rpm / 500 rpm/s fired on noise (twice with no ball, and 0.1-0.5 s before the ball in both real shots, then stayed
    // disarmed for it). 40 rpm / 1000 rpm/s: no noise trigger in the three logs, fires 50-70 ms before each ball's bottom.
    private static final double BOOST_DROP_RATE = 1000.0;
    private static final double BOOST_DROP_RPM = 40.0;
    private static final double BOOST_REARM_RPM = 10.0;
    private static final long BOOST_DURATION_NS = 65_000_000L;
    private static final double MAX_BOOST_POWER = 0.15;
    /** Integral, as tested in TEST Shooter sweep S6 (TUNED_IMC): only while |measErr| < iZoneRpm and not while the output is saturated in
     *  measErr's direction, |kI * integral| <= 0.10 power, reset when the target jumps by more than iResetRpm. kI 0 = off. */
    @Doc(value = "RPM hatasinin integrali basina guc (0 = kapali)", unit = "guc/(rpm*s)")
    public static double kI = 0.0005;
    @Doc(value = "Integral yalniz hata bundan kucukken birikir", unit = "rpm", advanced = true)
    public static double iZoneRpm = 30.0;
    @Doc(value = "Hedef bir dongude bundan fazla degisirse integral sifirlanir (mesafeyle kucuk degisimler sifirlamaz)", unit = "rpm", advanced = true)
    public static double iResetRpm = 120.0;
    @Doc(value = "State Predictor (FSA) olu zaman: motor+sensor gecikmesi (0 = predictor kapali, saf PI)", unit = "s", advanced = true)
    public static double deadTimeSec = 0.053;
    @Doc(value = "State Predictor (FSA) motor ivme sabiti K/tau (12 V esdeger guc basina rpm/s)", unit = "rpm/(u*s)", advanced = true)
    public static double plantAccel = 4462.5;
    @Doc(value = "Zaman-bazli RPM LPF zaman sabiti (0 = eski rpmFilter EMA; >0 = 2000-tick salinimini suzer ve FSA gecikmesine eklenir)", unit = "s", advanced = true)
    public static double rpmFilterTauSec = 0.028;
    private static final double COAST_TAU_SEC = 0.79; // measured FLOAT coast-down tau (14 Dec burst logs: -1390 rpm/s @ 1100 rpm)
    @CodeOnly @Doc(value = "Yalniz FF'e hizli pil voltaji kompanzasyonu (12 / clamp(V, 9..14)); PI'ye dokunmaz (14 Ara)")
    public static boolean ffVoltageComp = true;
    public static final double MIN_COMP_VOLTAGE = 9.0;
    public static final double MAX_COMP_VOLTAGE = 14.0;
    @CodeOnly @Doc(value = "Eski tam voltaj kompanzasyonu (FF+PI, kapali tut; MatchDesk icin)", advanced = true)
    public static boolean voltageComp = false;
    @CodeOnly @Doc(value = "kS/kV bu voltaja gore; voltageComp acikken pil dusunce guc otomatik artar", unit = "V", advanced = true)
    public static double nominalVoltage = 12.0;
    /** isReady() toleransi. */
    @Doc(value = "Atis icin hazir sayilma toleransi", unit = "rpm")
    public static double readyToleranceRpm = 20.0;
    @Doc(value = "isReady() icin hedef bandinda kesintisiz kalma suresi (0 = anlik)", unit = "s", advanced = true)
    public static double readySettleSec = 0.040;
    @Doc(value = "Izin verilen en yuksek hedef (teker rpm; acik-dongu maks ~2515-3000 rpm, 2200 rpm @ 12 V ~%88 guc)", unit = "rpm")
    @CodeOnly public static double maxRpm = RobotConstants.SHOOTER_MAX_RPM;
    /** Fazla hizda ters guc verme (kayis/teker icin). */
    @Doc(value = "Fazla hizda ters guc ver (fren). Kayis icin kapali tut", advanced = true)
    @CodeOnly public static boolean allowNegativePower = false;
    /** RPM filtresi: yeni olcumun agirligi (0..1). 1 = filtresiz. */
    @Doc(value = "RPM filtresi (yeni olcumun agirligi, 0..1)", advanced = true)
    public static double rpmFilter = 0.6;

    public enum Mode { OFF, VELOCITY, OPEN_LOOP }
    /** Single-motor diagnostic mask (used only by OPEN_LOOP motor check in ShooterTunar). */
    public enum MotorMask { BOTH, MOTOR1, MOTOR2 }

    private final DcMotorEx motor1;
    private final DcMotorEx motor2;
    private final EncoderVelocity encoderVelocity = new EncoderVelocity();

    /** Expands the hub's signed 16-bit velocity using the slope of its full-width position. */
    public static final class EncoderVelocity {
        private static final double VELOCITY_PERIOD = 65536.0;
        private int previousPosition;
        private double previousSec = Double.NaN;
        private double positionVelocity;

        public double update(int position, double hubVelocity, double nowSec) {
            double elapsed = nowSec - previousSec;
            if (Double.isNaN(elapsed) || elapsed < 0.0) {
                previousPosition = position;
                previousSec = nowSec;
                positionVelocity = hubVelocity;
            } else if (elapsed >= 0.010) {
                if (elapsed <= 0.2) {
                    int delta = position - previousPosition;
                    positionVelocity = delta / elapsed;
                }
                previousPosition = position;
                previousSec = nowSec;
            }
            return hubVelocity + VELOCITY_PERIOD * Math.round((positionVelocity - hubVelocity) / VELOCITY_PERIOD);
        }
    }

    private Mode mode = Mode.OFF;
    private MotorMask motorMask = MotorMask.BOTH;
    private double targetRpm = 0.0;
    private double openLoopPower = 0.0;
    private double rpm = 0.0;
    private double rawRpm = 0.0;
    private double predictedRpm = 0.0;
    private int ticks = 0;
    private int prevTicks = 0;
    private boolean hasPrevTicks = false;
    private double noTickSec = 0.0;
    private boolean encoderSuspect = false;
    private double power = 0.0;
    private double lastWritten1 = Double.NaN;
    private double lastWritten2 = Double.NaN;
    private double integ = 0.0;
    private double integTarget = Double.NaN;
    private double dFiltRpm = Double.NaN;
    private long lastNs = 0L;
    private double readyInBandSec = 0.0;
    // Fixed-size ring buffer of applied commands for FSA state predictor (0 heap alloc per loop)
    private static final int HIST_CAP = 64;
    private final double[] histU = new double[HIST_CAP];
    private final double[] histP = new double[HIST_CAP];
    private final double[] histDt = new double[HIST_CAP];
    private int histHead = 0;
    private int histCount = 0;
    private boolean recoveryArmed, shotRecovery;
    private long lastFeedNs = Long.MIN_VALUE;
    private long recoveryStartedNs;
    private double recoveryInBandSec;
    private boolean boostArmed = true;
    private double boostReferenceRpm = Double.NaN;
    private double boostRearmSec;
    private long boostUntilNs = Long.MIN_VALUE;
    private double boostPower;

    public Shooter(HardwareMap hardwareMap) {
        motor1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        motor2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        for (DcMotorEx m : new DcMotorEx[]{motor1, motor2}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        applyDirections();
    }

    private Boolean applied1 = null;
    private Boolean applied2 = null;

    private void applyDirections() {
        if (applied1 == null || applied1 != motor1Reversed || applied2 != motor2Reversed) {
            motor1.setDirection(motor1Reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            motor2.setDirection(motor2Reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            applied1 = motor1Reversed;
            applied2 = motor2Reversed;
            lastWritten1 = Double.NaN;
            lastWritten2 = Double.NaN;
        }
    }

    // ------------------------------------------------------------------ komut
    public void setTargetRpm(double target) {
        targetRpm = Range.clip(target, 0.0, maxRpm);
        motorMask = MotorMask.BOTH;
        mode = targetRpm > 0 ? Mode.VELOCITY : Mode.OFF;
    }

    /** Ayar icin: sabit guc (-1..1), hiz dongusu kapali. */
    public void setOpenLoopPower(double p) {
        setOpenLoopPower(p, MotorMask.BOTH);
    }

    /** Tek motor testi icin: yalniz secili motora guc ver, digeri FLOAT (0). */
    public void setOpenLoopPower(double p, MotorMask mask) {
        openLoopPower = Range.clip(p, -1.0, 1.0);
        motorMask = mask != null ? mask : MotorMask.BOTH;
        mode = Mode.OPEN_LOOP;
        clearShotRecovery();
        clearShotBoost();
    }

    public void stop() {
        targetRpm = 0.0;
        motorMask = MotorMask.BOTH;
        mode = Mode.OFF;
        clearPredictor();
        clearShotRecovery();
        clearShotBoost();
    }

    /** Clears integral, predictor command queue, derivative filter and ready timer (used between tuner candidates). */
    public void resetController() {
        integ = 0.0;
        integTarget = Double.NaN;
        dFiltRpm = Double.NaN;
        readyInBandSec = 0.0;
        clearPredictor();
        clearShotRecovery();
        clearShotBoost();
    }

    private void clearPredictor() {
        histCount = 0;
        histHead = 0;
    }

    private void pushCommand(double uEff, double pApplied, double dt) {
        if (dt <= 0.0) return;
        histU[histHead] = uEff;
        histP[histHead] = pApplied;
        histDt[histHead] = dt;
        histHead = (histHead + 1) % HIST_CAP;
        if (histCount < HIST_CAP) histCount++;
    }

    /**
     * Exact Finite-Spectrum-Assignment (FSA, Manitius-Olbrot) state predictor:
     * starts from the current filtered measurement y_f and integrates the already-applied motor commands
     * covering the last L_eff = deadTimeSec + rpmFilterTauSec seconds forward through the equilibrium-consistent
     * flywheel model dw/dt = plantAccel * (u_eff - (kS + kV*w + distU)) (or -w/COAST_TAU_SEC while coasting),
     * where distU is the integral's learned 12 V-equivalent steady load offset (offset-free FSA).
     * Zero open-loop drift on ball impacts; when deadTimeSec <= 0 returns measuredRpm unchanged.
     */
    private double predictRpm(double measuredRpm, double distU) {
        if (deadTimeSec <= 0.0 || plantAccel <= 0.0 || histCount == 0) return measuredRpm;
        double horizon = deadTimeSec + (rpmFilterTauSec > 0.0 ? rpmFilterTauSec : 0.0);
        // Walk backwards from newest to find how many entries cover `horizon` seconds
        double span = 0.0;
        int used = 0;
        for (int k = 1; k <= histCount; k++) {
            int idx = (histHead - k + HIST_CAP) % HIST_CAP;
            span += histDt[idx];
            used = k;
            if (span >= horizon) break;
        }
        double excess = Math.max(0.0, span - horizon);
        double wPred = measuredRpm;
        for (int k = used; k >= 1; k--) {
            int idx = (histHead - k + HIST_CAP) % HIST_CAP;
            double sdt = (k == used) ? Math.max(0.0, histDt[idx] - excess) : histDt[idx];
            if (sdt <= 0.0) continue;
            double dw = histP[idx] <= 1e-4
                    ? (-wPred / COAST_TAU_SEC)
                    : plantAccel * (histU[idx] - (kS + kV * wPred + distU));
            wPred = Math.max(0.0, wPred + dw * sdt);
        }
        return wPred;
    }

    // ------------------------------------------------------------------ okuma
    public double rpm() {
        return rpm;
    }

    /** Wheel RPM of this loop before the rpmFilter (log only). */
    public double rawRpm() {
        return rawRpm;
    }

    /** Delay-compensated predicted wheel RPM used by the controller (equals rpm() when deadTimeSec == 0). */
    public double predictedRpm() {
        return predictedRpm;
    }

    /** Read-only warning: motor pushed above kS+0.15 for >= 0.35 s while encoder read 0 ticks/RPM (does NOT alter control). */
    public boolean isEncoderSuspect() {
        return encoderSuspect;
    }

    /** Shooter encoder position of this loop (log only). */
    public int ticks() {
        return ticks;
    }

    /** shooter1 motor akimi (A). Ayri hub okumasi (~2 ms): yalniz testlerde cagir. */
    public double motor1Amps() {
        return motor1.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS);
    }

    /** shooter2 motor akimi (A). Ayri hub okumasi (~2 ms): yalniz testlerde cagir. */
    public double motor2Amps() {
        return motor2.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS);
    }

    public double targetRpm() {
        return mode == Mode.VELOCITY ? targetRpm : 0.0;
    }

    public double errorRpm() {
        return targetRpm() - rpm;
    }

    public double power() {
        return power;
    }

    public Mode mode() {
        return mode;
    }

    public boolean isReady() {
        boolean inBand = mode == Mode.VELOCITY && targetRpm > 0 && Math.abs(errorRpm()) < readyToleranceRpm;
        return readySettleSec <= 0.0 ? inBand : (inBand && readyInBandSec >= readySettleSec);
    }

    public boolean isRecoveringShot() {
        return shotRecovery;
    }

    /** Additional motor duty after voltage compensation and output limiting. */
    public double shotBoost() {
        return boostPower;
    }

    private void clearShotRecovery() {
        recoveryArmed = false;
        shotRecovery = false;
        lastFeedNs = Long.MIN_VALUE;
        recoveryInBandSec = 0.0;
    }

    private void updateShotRecovery(boolean feeding, double error, long now, double dt) {
        boolean inBand = Math.abs(error) <= SHOT_RECOVERED_RPM;
        if (inBand) recoveryArmed = true;
        if (feeding && recoveryArmed) lastFeedNs = now;

        if (shotRecovery) {
            recoveryInBandSec = inBand ? recoveryInBandSec + dt : 0.0;
            if (recoveryInBandSec >= SHOT_SETTLE_SEC || now - recoveryStartedNs >= MAX_RECOVERY_NS) {
                clearShotRecovery();
                recoveryArmed = inBand;
            }
        } else if (lastFeedNs != Long.MIN_VALUE && now - lastFeedNs <= FEED_LINGER_NS && error >= SHOT_DROP_RPM) {
            shotRecovery = true;
            recoveryStartedNs = now;
        }
    }

    private void clearShotBoost() {
        boostArmed = true;
        boostReferenceRpm = Double.NaN;
        boostRearmSec = 0.0;
        boostUntilNs = Long.MIN_VALUE;
        boostPower = 0.0;
    }

    private double shotBoostRequest(boolean feeding, double error, long now, double dt) {
        if (shotBoostPower <= 0.0) return 0.0;
        if (Double.isNaN(boostReferenceRpm) || dt <= 0.0 || dt >= 0.1) {
            boostReferenceRpm = rpm;
            boostUntilNs = Long.MIN_VALUE;
            boostRearmSec = 0.0;
            return 0.0;
        }
        double dropRate = (boostReferenceRpm - rpm) / BOOST_SLOPE_SEC;
        boostReferenceRpm += dt / (BOOST_SLOPE_SEC + dt) * (rpm - boostReferenceRpm);

        if (error <= 0.0) boostUntilNs = Long.MIN_VALUE;
        if (now < boostUntilNs) return Math.min(shotBoostPower, MAX_BOOST_POWER);

        if (!boostArmed) {
            boostRearmSec = Math.abs(error) <= BOOST_REARM_RPM ? boostRearmSec + dt : 0.0;
            boostArmed = boostRearmSec >= SHOT_SETTLE_SEC;
        }
        if (boostArmed && recoveryArmed && feeding && error >= BOOST_DROP_RPM && dropRate >= BOOST_DROP_RATE) {
            boostArmed = false;
            boostRearmSec = 0.0;
            boostUntilNs = now + BOOST_DURATION_NS;
            return Math.min(shotBoostPower, MAX_BOOST_POWER);
        }
        return 0.0;
    }

    // ------------------------------------------------------------------ dongu
    /** Her dongude bir kez (Hubs.update()'ten SONRA) cagir. */
    public void update(double batteryVoltage) {
        update(batteryVoltage, false);
    }

    public void update(double batteryVoltage, boolean feeding) {
        applyDirections(); // Panels'tan yon degisirse aninda gecsin

        long now = System.nanoTime();
        double dt = lastNs == 0L ? 0.0 : Math.min(0.1, (now - lastNs) * 1e-9); // a stalled loop adds at most 100 ms
        lastNs = now;

        double sign = encoderReversed ? -1.0 : 1.0;
        ticks = motor1.getCurrentPosition();
        boolean sameTicks = hasPrevTicks && Math.abs(ticks - prevTicks) <= 2;
        prevTicks = ticks;
        hasPrevTicks = true;
        double velocity = encoderVelocity.update(ticks, motor1.getVelocity(), now * 1e-9);
        double measured = sign * velocity * 60.0 / ticksPerRev * wheelPerMotor;
        rawRpm = measured;
        if (mode == Mode.VELOCITY && targetRpm > 0.0 && power > kS + 0.15 && Math.abs(rawRpm) < 50.0 && sameTicks) {
            noTickSec += dt;
            if (noTickSec >= 0.35) encoderSuspect = true;
        } else {
            noTickSec = 0.0;
            if (Math.abs(rawRpm) >= 100.0 || mode == Mode.OFF) encoderSuspect = false;
        }
        if (rpmFilterTauSec > 0.0) {
            if (dt <= 0.0 || dt >= 0.1) rpm = measured;
            else rpm += (dt / (rpmFilterTauSec + dt)) * (measured - rpm);
        } else {
            rpm = rpmFilter * measured + (1.0 - rpmFilter) * rpm;
        }

        double v = batteryVoltage > 1.0 ? batteryVoltage : nominalVoltage;
        double dTerm = 0.0;
        if (Double.isNaN(dFiltRpm) || dt <= 0.0 || dt >= 0.1) {
            dFiltRpm = rawRpm;
        } else {
            double prevD = dFiltRpm;
            dFiltRpm += (dt / (D_TAU_SEC + dt)) * (rawRpm - dFiltRpm);
            if (kD > 0.0) {
                double dRpmDt = (dFiltRpm - prevD) / dt;
                dTerm = -Range.clip(kD * dRpmDt, -D_MAX_POWER, D_MAX_POWER);
            }
        }
        double out;
        switch (mode) {
            case VELOCITY: {
                if (Double.isNaN(integTarget) || Math.abs(targetRpm - integTarget) > iResetRpm) {
                    integ = 0.0;
                }
                if (Double.isNaN(integTarget) || Math.abs(targetRpm - integTarget) > Math.min(50.0, iResetRpm)) {
                    clearShotRecovery();
                    clearShotBoost();
                }
                integTarget = targetRpm;
                double vComp = Range.clip(v, MIN_COMP_VOLTAGE, MAX_COMP_VOLTAGE);
                double iTerm = kI * integ;
                double distU = voltageComp ? iTerm : (iTerm * vComp / nominalVoltage);
                predictedRpm = predictRpm(rpm, distU);
                double err = targetRpm - predictedRpm;
                double measErr = targetRpm - rpm;
                updateShotRecovery(feeding, measErr, now, dt);
                double proportionalGain = shotRecovery ? Math.max(kP, shotRecoveryKP) : kP;
                double lo = allowNegativePower ? -1.0 : 0.0;
                double ff = kS * Math.signum(targetRpm) + kV * targetRpm;
                if (ffVoltageComp && !voltageComp && batteryVoltage > 1.0) {
                    ff *= nominalVoltage / vComp;
                }
                double rawBase;
                if (bangBandRpm > 0.0 && err > bangBandRpm) {
                    rawBase = 1.0;
                } else if (bangBandRpm > 0.0 && err < -bangBandRpm) {
                    rawBase = lo;
                } else {
                    double quad = kQ > 0.0 ? kQ * err * Math.abs(err) : 0.0;
                    rawBase = ff + proportionalGain * err + quad + iTerm + dTerm;
                }
                double base = voltageComp ? rawBase * nominalVoltage / v : rawBase;
                double rawExtra = shotBoostRequest(feeding, measErr, now, dt);
                double extra = voltageComp ? rawExtra * nominalVoltage / v : rawExtra;
                out = Range.clip(base + extra, lo, 1.0);
                boostPower = out - Range.clip(base, lo, 1.0);
                if (kI != 0.0 && Math.abs(measErr) < iZoneRpm && !(out >= 1.0 && measErr > 0.0) && !(out <= lo && measErr < 0.0)) {
                    integ = Range.clip(integ + measErr * dt, -0.10 / Math.abs(kI), 0.10 / Math.abs(kI));
                }
                pushCommand(out * vComp / nominalVoltage, out, dt);
                boolean inBand = targetRpm > 0 && Math.abs(measErr) < readyToleranceRpm;
                readyInBandSec = inBand ? Math.min(10.0, readyInBandSec + dt) : 0.0;
                break;
            }
            case OPEN_LOOP:
                predictedRpm = rpm;
                integ = 0.0;
                integTarget = Double.NaN;
                readyInBandSec = 0.0;
                clearPredictor();
                out = openLoopPower;
                break;
            case OFF:
            default:
                predictedRpm = rpm;
                clearPredictor();
                clearShotRecovery();
                clearShotBoost();
                integ = 0.0;
                integTarget = Double.NaN;
                readyInBandSec = 0.0;
                out = 0.0;
                break;
        }
        power = out;
        double p1 = (mode == Mode.OPEN_LOOP && motorMask == MotorMask.MOTOR2) ? 0.0 : out;
        double p2 = (mode == Mode.OPEN_LOOP && motorMask == MotorMask.MOTOR1) ? 0.0 : out;
        if (Double.isNaN(lastWritten1) || Math.abs(p1 - lastWritten1) > 1e-3) {
            motor1.setPower(p1);
            lastWritten1 = p1;
        }
        if (Double.isNaN(lastWritten2) || Math.abs(p2 - lastWritten2) > 1e-3) {
            motor2.setPower(p2);
            lastWritten2 = p2;
        }
    }
}
