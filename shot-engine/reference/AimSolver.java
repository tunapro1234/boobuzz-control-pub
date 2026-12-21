/*
 * REFERENCE CODE ONLY — Team #25577 TeamCode integration, requires FTC SDK / Pedro Pathing / RobotConstants.
 * For standalone pure-Java 8 runtime & generator, use shot-engine/java/{ShotTableM7,ShotTableGen,BucketShotSolver}.java.
 */
package org.firstinspires.ftc.teamcode.aim;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.CodeOnly;
import org.firstinspires.ftc.teamcode.config.Doc;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.simple.Turret;

/**
 * Robot pozu + hedef noktasi -> taret acisi ve mesafe.
 *
 *   taret noktasi: xt = xr + ox*cos(th) - oy*sin(th),  yt = yr + ox*sin(th) + oy*cos(th)
 *   thHedef = atan2(yh - yt, xh - xt)
 *   thTaret = wrap(thHedef - thRobot) + aimTrimDeg (+ kirmizida redTrimDeg)
 *   d = hipotenus(xh - xt, yh - yt)  -> ShotTable
 */
@Configurable
public class AimSolver {
    /**
     * Mac ici nisan duzeltmesi (+ = saat yonunun tersi): TeleOp 2. kumanda d-pad sol +1 / sag -1, en cok +-TRIM_MAX_DEG.
     * 13 Aralik (Tuna): AYAR DEGIL (@CodeOnly: dosyaya yazilmaz, ayar sayfasinda yok) ve her OpMode INIT'inde 0
     * (Robot kurucusu): TeleOp'ta verilen ofset sonraki maca / otonoma tasinmaz. Eskiden static ayardi, herhangi bir Kaydet
     * onu dosyaya yaziyordu (robotta -5 kalmisti). Kalici sapma trimle gizlenmez: poz / taret sifiri duzeltilir.
     */
    @CodeOnly public static double aimTrimDeg = 0.0;
    public static final double TRIM_MAX_DEG = RobotConstants.AIM_TRIM_MAX_DEG;
    @Doc(value = "Yalniz KIRMIZI'da aimTrimDeg'e eklenir (+ = saat yonunun tersi). 6 Aralik yarisma: 8; 10 Aralik (Yigit): 0, "
            + "trim poz/hedef hatasini gizliyordu (robottaki kayit 10 Aralik'ta bir kez 0 yapildi)", unit = "deg")
    @CodeOnly public static double redTrimDeg = 0.0;

    /** Trimi d kadar kaydirir, +-TRIM_MAX_DEG'de durur. Degisti mi (sinirdaysa false). */
    public static boolean nudgeTrim(double d) {
        double n = Math.max(-TRIM_MAX_DEG, Math.min(TRIM_MAX_DEG, aimTrimDeg + d));
        boolean changed = n != aimTrimDeg;
        aimTrimDeg = n;
        return changed;
    }

    /** Ittifaka gore toplam nisan duzeltmesi. */
    public static double trimFor(Alliance a) {
        return aimTrimDeg + (a == Alliance.RED ? redTrimDeg : 0.0);
    }

    public static class Solution {
        public final double turretDeg;     // robota gore istenen taret acisi (trim dahil, -180..180)
        public final double distanceIn;    // taret ekseninden hedefe yatay mesafe
        public final double fieldAngleDeg; // taretten hedefe saha acisi
        public final double turretX;
        public final double turretY;

        Solution(double turretDeg, double distanceIn, double fieldAngleDeg, double turretX, double turretY) {
            this.turretDeg = turretDeg;
            this.distanceIn = distanceIn;
            this.fieldAngleDeg = fieldAngleDeg;
            this.turretX = turretX;
            this.turretY = turretY;
        }
    }

    /** Taret ekseninin saha konumu. */
    /**
     * Taret ekseninin poz merkezine gore konumu (ox ileri +, oy sol +): CAD'deki yer (teker ortasina gore) eksi
     * Pinpoint ofsetlerinin gosterdigi poz merkezi. FieldGeom.turretForward/turretLeft.
     */
    public static double[] turretPos(Pose robot) {
        double turretOffsetX = FieldGeom.turretForward(), turretOffsetY = FieldGeom.turretLeft();
        double th = robot.heading();
        return new double[]{robot.x() + turretOffsetX * Math.cos(th) - turretOffsetY * Math.sin(th),
                robot.y() + turretOffsetX * Math.sin(th) + turretOffsetY * Math.cos(th)};
    }

    public static Solution solve(Pose robot, double targetX, double targetY) {
        return solve(robot, targetX, targetY, aimTrimDeg);
    }

    /**
     * Taret (aimX, aimY)'ye bakar, mesafe (distX, distY)'ye (FieldTargets.aimDepthIn: taret agzin icine, ShotTable mesafesi
     * agiz ortasina). Ayni nokta verilirse solve(robot, x, y, trim) ile ayni.
     */
    public static Solution solve(Pose robot, double aimX, double aimY, double distX, double distY, double trimDeg) {
        Solution s = solve(robot, aimX, aimY, trimDeg);
        return new Solution(s.turretDeg, Math.hypot(distX - s.turretX, distY - s.turretY), s.fieldAngleDeg, s.turretX, s.turretY);
    }

    public static Solution solve(Pose robot, double targetX, double targetY, double trimDeg) {
        double th = robot.heading();
        double cos = Math.cos(th);
        double sin = Math.sin(th);
        double turretOffsetX = FieldGeom.turretForward(), turretOffsetY = FieldGeom.turretLeft();
        double xt = robot.x() + turretOffsetX * cos - turretOffsetY * sin;
        double yt = robot.y() + turretOffsetX * sin + turretOffsetY * cos;

        double dx = targetX - xt;
        double dy = targetY - yt;
        double fieldAngle = Math.toDegrees(Math.atan2(dy, dx));
        double turret = Turret.wrap180(fieldAngle - Math.toDegrees(th)) + trimDeg;
        return new Solution(Turret.wrap180(turret), Math.hypot(dx, dy), fieldAngle, xt, yt);
    }

    /**
     * Taret (aimX, aimY)'ye leadYawDeg kadar onleme ekleyerek bakar, mesafe (distX, distY)'ye.
     * leadYawDeg hem fieldAngleDeg hem turretDeg'e eklenip -180..180 araligina sarilir,
     * boylece Robot.feedTurretSpeed() onlemeli saha acisini otomatik turetir.
     */
    public static Solution solveWithLead(Pose robot, double aimX, double aimY, double distX, double distY,
                                         double trimDeg, double leadYawDeg) {
        double th = robot.heading();
        double cos = Math.cos(th);
        double sin = Math.sin(th);
        double turretOffsetX = FieldGeom.turretForward(), turretOffsetY = FieldGeom.turretLeft();
        double xt = robot.x() + turretOffsetX * cos - turretOffsetY * sin;
        double yt = robot.y() + turretOffsetX * sin + turretOffsetY * cos;

        double dx = aimX - xt;
        double dy = aimY - yt;
        double fieldAngle = Turret.wrap180(Math.toDegrees(Math.atan2(dy, dx)) + leadYawDeg);
        double turret = Turret.wrap180(fieldAngle - Math.toDegrees(th) + trimDeg);
        return new Solution(turret, Math.hypot(distX - xt, distY - yt), fieldAngle, xt, yt);
    }
}
