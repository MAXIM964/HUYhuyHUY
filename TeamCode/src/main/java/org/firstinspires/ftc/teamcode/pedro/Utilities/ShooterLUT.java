
package org.firstinspires.ftc.teamcode.pedro.Utilities;

import com.bylazar.configurables.annotations.Configurable;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

@Configurable
public class ShooterLUT {

    // =================================
    // CALIBRATION POINT 1
    // =================================

    public  double DISTANCE_1 = 0.794004; // ЛЕВАЯ ПОЗИЦИЯ
    public  double RPM_1 = 2100;
    public  double SERVO_1 = 0.55;
    public  double KP_1 = 0.0033;
    public  double KV_1 = 0.00022;

    // =================================
    // CALIBRATION POINT 2
    // =================================

    public  double DISTANCE_2 = 1.14; // НЕ ТРОГАТЬ
    public  double RPM_2 = 2300;
    public  double SERVO_2 = 0.65;
    public  double KP_2 = 0.0025;
    public  double KV_2 = 0.000265;

    // =================================
    // CALIBRATION POINT 3
    // =================================

    public  double DISTANCE_3 = 1.38;
    public  double RPM_3 = 2450;
    public  double SERVO_3 = 0.68;
    public  double KP_3 = 0.00265;
    public  double KV_3 = 0.00022;


    private static class CalibrationPoint {

        double distance;
        double velocity;
        double servoPosition;
        double kP;
        double kV;

        CalibrationPoint(
                double distance,
                double velocity,
                double servoPosition,
                double kP,
                double kV
        ) {
            this.distance = distance;
            this.velocity = velocity;
            this.servoPosition = servoPosition;
            this.kP = kP;
            this.kV = kV;
        }
    }


    private List<CalibrationPoint> getTable() {

        List<CalibrationPoint> table = new ArrayList<>();

        table.add(new CalibrationPoint(
                DISTANCE_1, RPM_1, SERVO_1, KP_1, KV_1
        ));

        table.add(new CalibrationPoint(
                DISTANCE_2, RPM_2, SERVO_2, KP_2, KV_2
        ));

        table.add(new CalibrationPoint(
                DISTANCE_3, RPM_3, SERVO_3, KP_3, KV_3
        ));

        // Автоматическая сортировка по дистанции
        Collections.sort(
                table,
                Comparator.comparingDouble(p -> p.distance)
        );

        return table;
    }


    public ShotParams getParams(double distance) {

        List<CalibrationPoint> table = getTable();

        CalibrationPoint first = table.get(0);
        CalibrationPoint last = table.get(table.size() - 1);

        if (distance <= first.distance) {
            return convert(first);
        }

        if (distance >= last.distance) {
            return convert(last);
        }

        for (int i = 0; i < table.size() - 1; i++) {

            CalibrationPoint a = table.get(i);
            CalibrationPoint b = table.get(i + 1);

            if (distance >= a.distance &&
                    distance <= b.distance) {

                double t = (distance - a.distance)
                        / (b.distance - a.distance);

                return new ShotParams(
                        interpolate(a.velocity, b.velocity, t),
                        interpolate(a.servoPosition, b.servoPosition, t),
                        interpolate(a.kP, b.kP, t),
                        interpolate(a.kV, b.kV, t)
                );
            }
        }

        return null;
    }


    private double interpolate(double a, double b, double t) {
        return a + (b - a) * t;
    }


    private ShotParams convert(CalibrationPoint point) {

        return new ShotParams(
                point.velocity,
                point.servoPosition,
                point.kP,
                point.kV
        );
    }


    public static class ShotParams {

        public final double velocity;
        public final double servoPosition;
        public final double kP;
        public final double kV;

        public ShotParams(
                double velocity,
                double servoPosition,
                double kP,
                double kV
        ) {
            this.velocity = velocity;
            this.servoPosition = servoPosition;
            this.kP = kP;
            this.kV = kV;
        }
    }
}
