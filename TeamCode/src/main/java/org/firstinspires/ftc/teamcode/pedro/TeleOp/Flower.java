package org.firstinspires.ftc.teamcode.pedro.TeleOp;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Flower {
    Servo servo1, servo2;

    public double currentPosition1 = 0.6;
    public double currentPosition2 = 0.6;

    double targetPosition1 = 0.05;
    double targetPosition2 = 0.05;



    public Flower(HardwareMap hardwareMap) {
        // 2, 3
        servo1 = hardwareMap.get(Servo.class, "SFL");
        servo2 = hardwareMap.get(Servo.class, "SFR");

        servo1.setDirection(Servo.Direction.REVERSE);

        servo1.setPosition(currentPosition1);
        servo2.setPosition(currentPosition2);
    }


    public void drive(boolean sost) {
        if (sost) {
            targetPosition1 = 0.6;
            targetPosition2 = 0.6;
        } else {
            targetPosition1 = 0.05;
            targetPosition2 = 0.05;
        }

        servo1.setPosition(targetPosition1);
        servo2.setPosition(targetPosition2);

        currentPosition1 = targetPosition1;
        currentPosition2 = targetPosition2;
    }
}