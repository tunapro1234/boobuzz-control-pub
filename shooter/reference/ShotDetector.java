package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.CodeOnly;
import org.firstinspires.ftc.teamcode.config.Doc;

/**
 * Top sayaci: her top shooter tekerinden gecerken RPM kisa bir an duser. Funnel beslerken (stopper acik, ya da durduktan
 * hemen sonra lingerSec icinde) RPM son tepeden dropRpm kadar duserse bir top sayilir; RPM dipten recoverRpm
 * kadar toparlaninca (ya da hedefe donunce) sayac yeniden kurulur.
 *
 * dropRpm TAHMIN: TEST 5'te Canli sekmesindeki shotDetector.lastDrop (her topun dusus derinligi) ile ayarla.
 * 5 Aralik olcumu (1000 rpm, 4 top): her top 100-110 rpm dusurdu, 4/4 sayildi; HAZIR'dayken tepe-dip gurultu
 * en cok 46 rpm. Varsayilan esik 50 rpm (onceki 75 rpm'den dusuruldu).
 */
@Configurable
public class ShotDetector {
    @Doc("RPM dususunden top say (kapaliysa otonom atisi sureyle biter)")
    @CodeOnly public static boolean enabled = true;
    @Doc(value = "Bir top sayilmasi icin son tepeden en az RPM dususu (5 Aralik, 1000 rpm: top 100-110, bos gurultu 40-46; Canli: shotDetector.lastDrop)", live = "shotDetector.lastDrop", unit = "rpm")
    public static double dropRpm = 50.0;
    @Doc(value = "Dusus sonrasi dipten bu kadar toparlaninca sonraki topa hazir", unit = "rpm")
    public static double recoverRpm = 30.0;
    @Doc(value = "Funnel durduktan sonra da bu kadar sure dusus say (top yolda)", unit = "s", advanced = true)
    public static double lingerSec = 0.3;

    private enum State { ARMED, DROPPED }

    private State state = State.ARMED;
    private double peak = 0.0, min = 0.0, lastDrop = 0.0;
    private int count = 0;
    private boolean justShot = false;
    private double feedSinceShotSec = 0.0;
    // per-ball feed record for the shot log: feed-start RPM and feeder restarts inside one ball (H13)
    private boolean wasFeeding = false, ballStarted = false;
    private int restarts = 0, lastRestarts = 0;
    private double feedStartRpm = Double.NaN, lastFeedStartRpm = Double.NaN, lastPeak = Double.NaN, lastFeedSec = 0.0;
    private final ElapsedTime sinceFeed = new ElapsedTime();
    private final ElapsedTime sinceShot = new ElapsedTime();
    private final ElapsedTime loop = new ElapsedTime();

    /** Her dongude shooter.update()'ten sonra cagir. */
    public void update(Shooter s, boolean feeding) {
        double dt = Math.min(loop.seconds(), 0.2);
        loop.reset();
        justShot = false;
        if (feeding) {
            sinceFeed.reset();
            feedSinceShotSec += dt;
        }
        double rpm = s.rpm();
        if (feeding && !wasFeeding) {
            if (ballStarted) restarts++;
            else { ballStarted = true; feedStartRpm = rpm; }
        }
        wasFeeding = feeding;
        boolean spinning = s.mode() == Shooter.Mode.VELOCITY && s.targetRpm() > 0;
        boolean active = enabled && spinning && (feeding || sinceFeed.seconds() < lingerSec);
        if (!active) {
            state = State.ARMED;
            peak = rpm;
            ballStarted = false;
            restarts = 0;
            return;
        }
        if (state == State.ARMED) {
            peak = Math.max(peak, rpm);
            if (peak - rpm > dropRpm) {
                state = State.DROPPED;
                min = rpm;
                count++;
                justShot = true;
                lastPeak = peak;
                lastRestarts = restarts;
                lastFeedStartRpm = feedStartRpm;
                lastFeedSec = feedSinceShotSec;
                restarts = 0;
                ballStarted = feeding; // burst: the next ball is already being fed, its start RPM is unknown
                feedStartRpm = Double.NaN;
                feedSinceShotSec = 0.0;
                sinceShot.reset();
            }
        } else {
            min = Math.min(min, rpm);
            lastDrop = peak - min;
            if (rpm - min > recoverRpm || rpm >= s.targetRpm() - Shooter.readyToleranceRpm) {
                state = State.ARMED;
                peak = rpm;
            }
        }
    }

    /** Sayaci sifirla (yeni atis adimi). */
    public void reset() {
        count = 0;
        feedSinceShotSec = 0.0;
        sinceShot.reset();
    }

    /** reset()'ten beri sayilan top. */
    public int count() {
        return count;
    }

    /** Bu dongude top sayildi. */
    public boolean justShot() {
        return justShot;
    }

    /** Son sayilan topun dusus derinligi (ayar icin). */
    public double lastDropRpm() {
        return lastDrop;
    }

    /** Son toptan (ya da reset'ten) beri feeder'in donerek gecirdigi sure: buyukse feeder bos. */
    public double feedSinceShotSec() {
        return feedSinceShotSec;
    }

    /** Last counted ball: highest RPM before its drop, i.e. wheel speed at contact. */
    public double lastPeakRpm() { return lastPeak; }
    /** Last counted ball: RPM when its feed started (NaN for balls 2+ of a continuous burst). */
    public double lastFeedStartRpm() { return lastFeedStartRpm; }
    /** Last counted ball: feeder 0->1 restarts after its feed started (H13: feeder stop-start inside a ball). */
    public int lastFeedRestarts() { return lastRestarts; }
    /** Last counted ball: feeder running time since the previous ball. */
    public double lastFeedSec() { return lastFeedSec; }
}
