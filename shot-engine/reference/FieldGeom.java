/*
 * REFERENCE CODE ONLY — Team #25577 TeamCode integration, requires FTC SDK / Pedro Pathing / RobotConstants.
 * For standalone pure-Java 8 runtime & generator, use shot-engine/java/{ShotTableM7,ShotTableGen,BucketShotSolver}.java.
 */
package org.firstinspires.ftc.teamcode.aim;

import org.firstinspires.ftc.teamcode.config.CodeOnly;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.Doc;
import org.firstinspires.ftc.teamcode.config.PedroSettings;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.Cell;

/**
 * Saha ve robot olculeri: duvara gore tanimlanan her yer (baslangic, park, GARDEN, FLOWER) buradan turetilir.
 *
 * Cerceve: Pedro koordinatlari, inc. Seyirciden bakinca sol alt kose (0, 0), x saga (mavi ittifak duvarina),
 * y seyirciden uzaga. Cerceve 144 in ve merkezi (72, 72): HIVE, hucreler ve atis yok bandi merkeze gore.
 * Gercek saha merkezde durur ama 144 in degil: 4 Aralik odometri testi (uc duvar isareti) poz merkezi teker
 * ortasi alininca duvardan duvara ~142 in, govde ortasi alininca ~140 in verdi; kilavuzdaki karo sahasi ~141 in.
 * Duvarlar wallMin() = 72 - fieldSizeIn/2 ve wallMax() = 72 + fieldSizeIn/2'de (141 in: 1,5 ve 142,5).
 *
 * Robot: intake'ten arkaya 453 mm, sagdan sola 420 mm (kullanici, 4 Aralik). CAD'deki yerler (RobotMontaj 13)
 * dort tekerin ortasina gore: teker ortasi arka kenardan 185 mm, Y (yan) pod 0,40 in onde, X (ileri) pod
 * yanalda 0, taret ekseni 0,15 in arkada ve ortada.
 * Pedro'nun poz merkezi teker ortasi DEGIL: Pinpoint pod ofsetleri (PedroSettings, AutoTune) hangi noktayi
 * gosteriyorsa o. Poz merkezi = pod noktasi - ofset; teker ortasina gore poseForward() ileride, poseLeft()
 * solda. Baslangic/duvar hesaplari ve taret ofseti (turretForward/Left) buradan turetilir: pod ofseti
 * degisince (AutoTune) hepsi birlikte kayar.
 *
 * HIVE'lar ve CELL agizlari da merkeze gore (mouthCenter): kirmizi HIVE x'te merkezin solunda, mavi saginda; iki
 * ittifakta da hucre A seyirci tarafinda. Bu yuzden hucreler 180 derece donmez (kirmizi A -> mavi B), x'te aynalanir.
 *
 * Mavi ittifak kirmizinin saha merkezi etrafinda 180 derece donmus halidir (saha firildak simetrili):
 * (x, y, yon) -> (144 - x, 144 - y, yon + 180). Saha merkezde oldugu icin duvarlar da yer degistirir.
 */
@Configurable
public class FieldGeom {
    @Doc(value = "Saha ic olcusu, duvardan duvara (kilavuz karo sahasi ~141; 4 Aralik odometri 140-142)", unit = "in")
    @CodeOnly public static double fieldSizeIn = 141.0;
    @Doc(value = "Robot boyu: intake ucundan arka kenara (453 mm)", unit = "in")
    @CodeOnly public static double robotLengthIn = 17.83;
    @Doc(value = "Robot eni: sagdan sola (420 mm)", unit = "in")
    @CodeOnly public static double robotWidthIn = 16.54;
    @Doc(value = "Dort tekerin ortasinin robot arka kenarina uzakligi (CAD 185 mm)", unit = "in")
    @CodeOnly public static double wheelCenterFromBackIn = 7.28;
    @Doc(value = "CAD: Y (yan) pod'un teker ortasina gore ileri konumu", unit = "in", advanced = true)
    @CodeOnly public static double yPodForwardIn = 0.40;
    @Doc(value = "CAD: X (ileri) pod'un teker ortasina gore sol konumu", unit = "in", advanced = true)
    @CodeOnly public static double xPodLeftIn = 0.0;
    @CodeOnly @Doc(value = "CAD: taret ekseninin teker ortasina gore ileri konumu", unit = "in", advanced = true)
    public static double turretForwardIn = -0.15;
    @CodeOnly @Doc(value = "CAD: taret ekseninin teker ortasina gore sol konumu", unit = "in", advanced = true)
    public static double turretLeftIn = 0.0;
    @Doc(value = "Pedro cercevesi (merkez bunun yarisi; HIVE ve hucreler merkeze gore)", unit = "in", advanced = true)
    @CodeOnly public static double frameIn = 144.0;
    // ---- HIVE ve yukari bakan CELL agzi (kilavuz bolum 9, Sekil 9-8..9-11; saha merkezine gore). Nisan noktasi buradan.
    @Doc(value = "HIVE merkezinin saha merkezinden x uzakligi (kilavuz 25,5 / 2): kirmizi merkez - bu, mavi merkez + bu", unit = "in", advanced = true)
    @CodeOnly public static double hiveOffsetXIn = 12.75;
    @Doc(value = "Yukari bakan CELL agzinin alt kenari: saha merkezinden y uzakligi (kilavuz cizimi; cerceve kenari 19,48)", unit = "in", advanced = true)
    @CodeOnly public static double mouthBottomOutIn = 19.26;
    @Doc(value = "Yukari bakan CELL agzinin alt kenari yuksekligi (ust kenar 65,6)", unit = "in", advanced = true)
    public static double mouthBottomZIn = 53.5;
    @Doc(value = "HIVE kolu egimi: agiz yataydan 90 - bu kadar egik, kolun ucundan disari ve yukari bakar", unit = "deg", advanced = true)
    public static double hiveTiltDeg = 30.0;
    @Doc(value = "Agiz besgeninin tepe yuksekligi (20 in genis, yan kenar 7,61): merkez alt kenardan bunun yarisi kadar yukarida", unit = "in", advanced = true)
    public static double mouthApexIn = 14.0;

    /** Saha merkezi (x ve y). */
    public static double center() {
        return frameIn / 2.0;
    }

    /** Kirmizi ittifak duvari x'i ve seyirci duvari y'si. */
    public static double wallMin() {
        return center() - fieldSizeIn / 2.0;
    }

    /** Mavi ittifak duvari x'i ve uzak duvar y'si. */
    public static double wallMax() {
        return center() + fieldSizeIn / 2.0;
    }

    /** Bir karo (6 x 6). */
    public static double tile() {
        return fieldSizeIn / 6.0;
    }

    /** Pedro poz merkezinin teker ortasina gore ileri konumu (pod noktasi - Pinpoint ofseti). */
    public static double poseForward() {
        return yPodForwardIn - PedroSettings.yPodOffset;
    }

    /** Pedro poz merkezinin teker ortasina gore sol konumu. */
    public static double poseLeft() {
        return xPodLeftIn - PedroSettings.xPodOffset;
    }

    /** Poz merkezinden arka kenara. */
    public static double centerFromBack() {
        return wheelCenterFromBackIn + poseForward();
    }

    /** Poz merkezinden on kenara. */
    public static double centerFromFront() {
        return robotLengthIn - centerFromBack();
    }

    /** Poz merkezinden robotun sol yanina. */
    public static double centerFromLeft() {
        return robotWidthIn / 2.0 - poseLeft();
    }

    /** Poz merkezinden robotun sag yanina. */
    public static double centerFromRight() {
        return robotWidthIn / 2.0 + poseLeft();
    }

    /** Taret ekseninin poz merkezine gore ileri konumu (AimSolver). */
    public static double turretForward() {
        return turretForwardIn - poseForward();
    }

    /** Taret ekseninin poz merkezine gore sol konumu (AimSolver). */
    public static double turretLeft() {
        return turretLeftIn - poseLeft();
    }

    /**
     * Yukari bakan CELL agzinin merkezi {x, y, z}: alt kenarin ortasindan agiz duzleminde tepeye dogru mouthApexIn / 2.
     * Kilavuz olculeriyle kirmizi A (59,25; 56,24; 59,56), B (59,25; 87,76), mavi x 84,75. Hucre A seyirci tarafi
     * (y < merkez), B uzak taraf; agiz HIVE kolunun ucundan disari (A: -y, B: +y) ve 30 derece yukari bakar.
     */
    public static double[] mouthCenter(Alliance a, Cell c) {
        double t = Math.toRadians(hiveTiltDeg), s = mouthSide(c), h = mouthApexIn / 2.0;
        return new double[]{center() + (a == Alliance.RED ? -hiveOffsetXIn : hiveOffsetXIn),
                center() + s * (mouthBottomOutIn - h * Math.sin(t)),
                mouthBottomZIn + h * Math.cos(t)};
    }

    /** Agiz ortasindan agiz normali boyunca depthIn kadar ICERIDEKI nokta {x, y, z} (0 = mouthCenter). */
    public static double[] mouthAimPoint(Alliance a, Cell c, double depthIn) {
        double[] m = mouthCenter(a, c), n = mouthNormal(c);
        return new double[]{m[0] - depthIn * n[0], m[1] - depthIn * n[1], m[2] - depthIn * n[2]};
    }

    /** Agiz normali {x, y, z} (birim, agizdan disari ve yukari): HIVE kolu yonu. */
    public static double[] mouthNormal(Cell c) {
        double t = Math.toRadians(hiveTiltDeg);
        return new double[]{0.0, mouthSide(c) * Math.cos(t), Math.sin(t)};
    }

    /** A agzi seyirciye (-y), B uzak duvara (+y) bakar. */
    private static double mouthSide(Cell c) {
        return c == Cell.A ? -1.0 : 1.0;
    }

    /** Kirmizi icin yazilmis pozu ittifaka cevir: mavi = saha merkezi etrafinda 180 derece. */
    public static Pose forAlliance(Alliance a, double x, double y, double headingDeg) {
        return a == Alliance.RED
                ? pose(x, y, headingDeg)
                : pose(2.0 * center() - x, 2.0 * center() - y, headingDeg + 180.0);
    }

    public static Pose pose(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg));
    }
}
