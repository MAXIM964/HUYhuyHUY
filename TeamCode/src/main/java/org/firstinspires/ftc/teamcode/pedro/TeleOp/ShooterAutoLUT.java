package org.firstinspires.ftc.teamcode.pedro.TeleOp;




import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.pedro.Utilities.ShooterLUT;

public class ShooterAutoLUT {

    // Координаты целей в координатах PedroPathing (дюймы)
    public static double HIVE1_X = 58;
    public static double HIVE1_Y = 53;

    public static double HIVE2_X = 58;
    public static double HIVE2_Y = 87;

    private static final double INCH_TO_METER = 0.0254;

    private final ShooterLUT lut = new ShooterLUT();

    public static class Solution {
        public final String targetName;
        public final double distanceInches;
        public final double distanceMeters;
        public final ShooterLUT.ShotParams params;

        public Solution(
                String targetName,
                double distanceInches,
                double distanceMeters,
                ShooterLUT.ShotParams params
        ) {
            this.targetName = targetName;
            this.distanceInches = distanceInches;
            this.distanceMeters = distanceMeters;
            this.params = params;
        }
    }

    public Solution calculate(Pose pose) {

        double x = pose.x();
        double y = pose.y();

        double distance1 = Math.hypot(
                HIVE1_X - x,
                HIVE1_Y - y
        );

        double distance2 = Math.hypot(
                HIVE2_X - x,
                HIVE2_Y - y
        );

        String targetName;
        double distance;

        if (distance1 <= distance2) {
            targetName = "HIVE 1";
            distance = distance1;
        } else {
            targetName = "HIVE 2";
            distance = distance2;
        }

        double distanceMeters = distance * INCH_TO_METER;

        ShooterLUT.ShotParams params =
                lut.getParams(distanceMeters);

        return new Solution(
                targetName,
                distance,
                distanceMeters,
                params
        );
    }
}
