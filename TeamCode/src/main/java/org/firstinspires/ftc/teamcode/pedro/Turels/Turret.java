
package org.firstinspires.ftc.teamcode.pedro.Turels;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Configurable
public class Turret {

    // HARDWARE
    public static String SERVO_1_NAME = "STL";
    public static String SERVO_2_NAME = "STR";

    public static String FEEDBACK_1_NAME = "STL_FB";
    public static String FEEDBACK_2_NAME = "STR_FB";

    // GEAR RATIO: servo shaft : turret
    public static double GEAR_RATIO = 2.0;

    // FEEDBACK CALIBRATION\
    // Initial assumption: 3.3 volts corresponds to one full servo-shaft rotation.
    // Verify this against the real analog readings.
    public static double FEEDBACK_VOLTS_PER_REV = 3.3;

    // Feedback direction. Do not change until you inspect the telemetry.
    public static double FEEDBACK_SIGN_1 = 1.0;
    public static double FEEDBACK_SIGN_2 = 1.0;

    // Motor direction. Do not change until feedback direction is verified.
    public static double SERVO_1_POWER_SIGN = 1.0;
    public static double SERVO_2_POWER_SIGN = 1.0;

    // TURRET LIMITS
    public static double MIN_ANGLE = -90;
    public static double MAX_ANGLE = 90;

    // SAFETY
    // Keep false during the first sensor test.
    public static boolean ENABLE_MOTOR_OUTPUT = true;

    public static double MAX_POWER = 1.0;
    public static double MAX_POWER_SLEW = 7.0;
    public static double TOLERANCE = 2.0;
    public static double SENSOR_DISAGREEMENT_LIMIT = 12.0;

    // CONTROLLER
    public static double kP = 0.008;
    public static double kI = 0.0;
    public static double kD = 0.0002;
    public static double kS = 0.02;
    public static double INTEGRAL_LIMIT = 20.0;

    private final CRServo servo1;
    private final CRServo servo2;

    private final AnalogInput feedback1;
    private final AnalogInput feedback2;

    private final ElapsedTime timer = new ElapsedTime();

    // Last measured voltages
    private double lastVoltage1;
    private double lastVoltage2;

    // Raw voltage changes converted to servo-shaft degrees
    private double deltaServo1;
    private double deltaServo2;

    // Accumulated servo-shaft angles
    private double accumulatedServo1;
    private double accumulatedServo2;

    // Calculated turret angles after gear reduction
    private double sensorAngle1;
    private double sensorAngle2;

    private double currentAngle;
    private double targetAngle;

    private double previousCurrentAngle;
    private double integral;
    private double outputPower;

    private double sensorDifference;

    private boolean sensorsValid;
    private boolean initialized;

    public Turret(HardwareMap hardwareMap) {

        servo1 = hardwareMap.get(CRServo.class, SERVO_1_NAME);
        servo2 = hardwareMap.get(CRServo.class, SERVO_2_NAME);

        feedback1 = hardwareMap.get(AnalogInput.class, FEEDBACK_1_NAME);
        feedback2 = hardwareMap.get(AnalogInput.class, FEEDBACK_2_NAME);

        servo1.setDirection(DcMotorSimple.Direction.FORWARD);
        servo2.setDirection(DcMotorSimple.Direction.FORWARD);

        lastVoltage1 = feedback1.getVoltage();
        lastVoltage2 = feedback2.getVoltage();

        sensorsValid = isVoltageValid(feedback1)
                && isVoltageValid(feedback2);

        initialized = sensorsValid;

        currentAngle = 0.0;
        targetAngle = 0.0;

        timer.reset();
    }

    private boolean isVoltageValid(AnalogInput input) {

        double voltage = input.getVoltage();
        double adcMax = input.getMaxVoltage();

        return Double.isFinite(voltage)
                && Double.isFinite(adcMax)
                && adcMax > 0.0
                && voltage >= 0.0
                && voltage <= adcMax + 0.05;
    }

    private double wrap180(double angle) {

        while (angle > 180.0) {
            angle -= 360.0;
        }

        while (angle < -180.0) {
            angle += 360.0;
        }

        return angle;
    }

    private double wrap360(double angle) {

        angle %= 360.0;

        if (angle < 0.0) {
            angle += 360.0;
        }

        return angle;
    }

    private double voltageToDegrees(double voltage) {

        if (FEEDBACK_VOLTS_PER_REV <= 0.0) {
            return Double.NaN;
        }

        return wrap360(
                voltage / FEEDBACK_VOLTS_PER_REV * 360.0
        );
    }

    private double voltageDeltaToDegrees(
            double currentVoltage,
            double previousVoltage
    ) {

        double voltageDelta = currentVoltage - previousVoltage;

        double degrees = voltageDelta
                / FEEDBACK_VOLTS_PER_REV
                * 360.0;

        return wrap180(degrees);
    }

    private void updateFeedback() {

        sensorsValid = isVoltageValid(feedback1)
                && isVoltageValid(feedback2);

        if (!sensorsValid || !initialized) {
            return;
        }

        double voltage1 = feedback1.getVoltage();
        double voltage2 = feedback2.getVoltage();

        deltaServo1 = voltageDeltaToDegrees(
                voltage1,
                lastVoltage1
        );

        deltaServo2 = voltageDeltaToDegrees(
                voltage2,
                lastVoltage2
        );

        lastVoltage1 = voltage1;
        lastVoltage2 = voltage2;

        accumulatedServo1 += deltaServo1 * FEEDBACK_SIGN_1;
        accumulatedServo2 += deltaServo2 * FEEDBACK_SIGN_2;

        sensorAngle1 = accumulatedServo1 / GEAR_RATIO;
        sensorAngle2 = accumulatedServo2 / GEAR_RATIO;

        sensorDifference = Math.abs(
                sensorAngle1 - sensorAngle2
        );

        currentAngle = (
                sensorAngle1 + sensorAngle2
        ) * 0.5;
    }

    public void setAngle(double angle) {

        targetAngle = Math.max(
                MIN_ANGLE,
                Math.min(MAX_ANGLE, angle)
        );
    }

    public void write() {

        double dt = Math.max(
                0.001,
                Math.min(timer.seconds(), 0.05)
        );

        timer.reset();

        updateFeedback();

        // Stop if feedback is invalid.
        if (!sensorsValid || !initialized) {
            stopMotors();
            return;
        }

        // Stop if the two sensors disagree.
        if (sensorDifference > SENSOR_DISAGREEMENT_LIMIT) {
            stopMotors();
            return;
        }

        // Diagnostic mode: read sensors, but do not move.
        if (!ENABLE_MOTOR_OUTPUT) {
            stopMotors();
            previousCurrentAngle = currentAngle;
            integral = 0.0;
            return;
        }

        double error = targetAngle - currentAngle;

        double derivative = -(
                currentAngle - previousCurrentAngle
        ) / dt;

        previousCurrentAngle = currentAngle;

        if (Math.abs(error) <= TOLERANCE) {

            integral = 0.0;

            outputPower = approach(
                    outputPower,
                    0.0,
                    MAX_POWER_SLEW * dt
            );

            setMotorPowers(outputPower);
            return;
        }

        integral += error * dt;

        integral = Math.max(
                -INTEGRAL_LIMIT,
                Math.min(INTEGRAL_LIMIT, integral)
        );

        double requested =
                kP * error
                        + kI * integral
                        + kD * derivative
                        + Math.copySign(kS, error);

        requested = Math.max(
                -MAX_POWER,
                Math.min(MAX_POWER, requested)
        );

        outputPower = approach(
                outputPower,
                requested,
                MAX_POWER_SLEW * dt
        );

        setMotorPowers(outputPower);
    }

    private double approach(
            double current,
            double target,
            double maxDelta
    ) {

        double difference = target - current;

        if (Math.abs(difference) <= maxDelta) {
            return target;
        }

        return current + Math.copySign(maxDelta, difference);
    }

    private void setMotorPowers(double power) {

        servo1.setPower(
                power * SERVO_1_POWER_SIGN
        );

        servo2.setPower(
                power * SERVO_2_POWER_SIGN
        );
    }

    private void stopMotors() {

        outputPower = 0.0;

        servo1.setPower(0.0);
        servo2.setPower(0.0);
    }

    public void stop() {
        stopMotors();
    }

    // ================= TELEMETRY GETTERS =================

    public double getCurrentAngle() {
        return currentAngle;
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    public double getPower() {
        return outputPower;
    }

    public double getSensorDifference() {
        return sensorDifference;
    }

    public boolean sensorsValid() {
        return sensorsValid;
    }

    public boolean ready() {

        return sensorsValid
                && initialized
                && sensorDifference <= SENSOR_DISAGREEMENT_LIMIT
                && Math.abs(targetAngle - currentAngle) <= TOLERANCE;
    }

    public double getVoltage1() {
        return feedback1.getVoltage();
    }

    public double getVoltage2() {
        return feedback2.getVoltage();
    }

    public double getAdcMax1() {
        return feedback1.getMaxVoltage();
    }

    public double getAdcMax2() {
        return feedback2.getMaxVoltage();
    }

    public double getRawAngle1() {
        return voltageToDegrees(feedback1.getVoltage());
    }

    public double getRawAngle2() {
        return voltageToDegrees(feedback2.getVoltage());
    }

    public double getDeltaServo1() {
        return deltaServo1;
    }

    public double getDeltaServo2() {
        return deltaServo2;
    }

    public double getSensorAngle1() {
        return sensorAngle1;
    }

    public double getSensorAngle2() {
        return sensorAngle2;
    }

    public void addEncoderTelemetry(Telemetry telemetry) {

//        telemetry.addLine("========== AXON ANALOG FEEDBACK ==========");
//
//        telemetry.addData("STL Voltage", "%.4f V", getVoltage1());
//        telemetry.addData("STR Voltage", "%.4f V", getVoltage2());
//
//        telemetry.addData("STL ADC Max", "%.3f V", getAdcMax1());
//        telemetry.addData("STR ADC Max", "%.3f V", getAdcMax2());
//
//        telemetry.addData("STL Raw Angle", "%.2f deg", getRawAngle1());
//        telemetry.addData("STR Raw Angle", "%.2f deg", getRawAngle2());
//
//        telemetry.addData("STL Delta", "%.3f deg", deltaServo1);
//        telemetry.addData("STR Delta", "%.3f deg", deltaServo2);
//
//        telemetry.addLine("========== CALCULATED TURRET ANGLES ==========");
//
//        telemetry.addData("STL Turret Angle", "%.2f deg", sensorAngle1);
//        telemetry.addData("STR Turret Angle", "%.2f deg", sensorAngle2);
//
//        telemetry.addData("Average Angle", "%.2f deg", currentAngle);
//        telemetry.addData("Target Angle", "%.2f deg", targetAngle);
//        telemetry.addData("Error", "%.2f deg", targetAngle - currentAngle);
//
//        telemetry.addData("Sensor Difference", "%.2f deg", sensorDifference);
//
//        telemetry.addLine("========== MOTOR CONTROL ==========");
//
//        telemetry.addData("Motor Output Enabled", ENABLE_MOTOR_OUTPUT);
//        telemetry.addData("Motor Power", "%.3f", outputPower);
//
//        telemetry.addData("Sensors Valid", sensorsValid);
//        telemetry.addData("Initialized", initialized);
//        telemetry.addData("Ready", ready());
    }
}