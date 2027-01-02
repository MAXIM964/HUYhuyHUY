
package org.firstinspires.ftc.teamcode.pedro.Auto;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Configurable
public class MainAutoShoot {

    public static double TICKS_PER_REV = 28.0;
    public static double GEAR_RATIO = 87.0 / 43.0;

    public static double kP = 0.0025;
    public static double kS = 0.12;
    public static double kV = 0.000265;

    public static double MAX_RPM = 3200;
    public static double RAMP_RPM_PER_SEC = 2900;
    public static double TARGET_RPM = 2300;

    public static double READY_TOLERANCE = 75;

    public static double SERVO_POSITION = 0.65;

    private DcMotorEx rawMotor;
    private Servo servo;
    private VoltageSensor voltage;

    private TelemetryManager panelsTelemetry;

    private boolean enabled = false;

    private double targetRPM = 0;
    private double measuredRPM = 0;

    private double currentVelocityTicks = 0;
    private double targetVelocityTicks = 0;

    private double error = 0;
    private double power = 0;
    private double battery = 12.0;

    private double servoPosition = SERVO_POSITION;

    private long lastTime = 0;

    public void init(HardwareMap hardwareMap) {

        rawMotor = hardwareMap.get(DcMotorEx.class, "motor1");
        servo = hardwareMap.get(Servo.class, "servo1");

        rawMotor.setDirection(DcMotor.Direction.REVERSE);
        rawMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rawMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        servo.setPosition(SERVO_POSITION);

        if (hardwareMap.voltageSensor.iterator().hasNext()) {
            voltage = hardwareMap.voltageSensor.iterator().next();
        }

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        lastTime = System.nanoTime();
    }

    // Основное управление автономом
    public void update(boolean enabled) {

        this.enabled = enabled;

        // Считывание скорости
        currentVelocityTicks = Math.abs(rawMotor.getVelocity());

        measuredRPM = currentVelocityTicks * 60.0
                / (TICKS_PER_REV * GEAR_RATIO);

        battery = voltage != null ? voltage.getVoltage() : 12.0;

        // Расчет времени
        long now = System.nanoTime();

        double dt = (now - lastTime) / 1_000_000_000.0;
        lastTime = now;

        dt = Range.clip(dt, 0.001, 0.1);

        // Целевая скорость
        double requestedRPM = enabled
                ? Math.min(TARGET_RPM, MAX_RPM)
                : 0;

        // Плавный разгон и торможение
        double maxChange = RAMP_RPM_PER_SEC * dt;

        if (targetRPM < requestedRPM) {
            targetRPM = Math.min(targetRPM + maxChange, requestedRPM);
        } else if (targetRPM > requestedRPM) {
            targetRPM = Math.max(targetRPM - maxChange, requestedRPM);
        }

        // Перевод RPM в ticks/sec
        targetVelocityTicks = targetRPM
                * GEAR_RATIO
                * TICKS_PER_REV / 60.0;

        error = targetVelocityTicks - currentVelocityTicks;

        // Регулятор
        if (targetRPM < 5) {

            power = 0;
            targetRPM = 0;
            targetVelocityTicks = 0;

        } else {

            power = kS
                    + kV * targetVelocityTicks
                    + kP * error;

            power = Range.clip(power, 0.0, 1.0);
        }

        // Применение мощности
        rawMotor.setPower(power);

        servo.setPosition(servoPosition);
    }

    public void setServoPosition(double position) {
        servoPosition = Range.clip(position, 0.0, 1.0);
    }

    public void moveServo(double delta) {
        setServoPosition(servoPosition + delta);
    }

    // Аварийная остановка
    public void stop() {

        enabled = false;

        targetRPM = 0;
        targetVelocityTicks = 0;
        power = 0;

        if (rawMotor != null) {
            rawMotor.setPower(0);
        }
    }

    // TELEMETRY
    public void sendPanelsTelemetry(Telemetry telemetry) {

        panelsTelemetry.debug("========== SHOOTER ==========", "");

        panelsTelemetry.debug("Enabled", enabled);
        panelsTelemetry.debug("Target RPM", targetRPM);
        panelsTelemetry.debug("Measured RPM", measuredRPM);

        panelsTelemetry.debug("Target Velocity", targetVelocityTicks);
        panelsTelemetry.debug("Current Velocity", currentVelocityTicks);

        panelsTelemetry.debug("Error", error);
        panelsTelemetry.debug("Power", power);
        panelsTelemetry.debug("Battery", battery);

        panelsTelemetry.debug("========== REGULATOR ==========", "");

        panelsTelemetry.debug("kP", kP);
        panelsTelemetry.debug("kS", kS);
        panelsTelemetry.debug("kV", kV);

        panelsTelemetry.debug("========== SERVO ==========", "");

        panelsTelemetry.debug("Servo Position", servoPosition);

        panelsTelemetry.debug("Ready", isReady());

        panelsTelemetry.update(telemetry);
    }

    // GETTERS

    public double getTargetRPM() {
        return targetRPM;
    }

    public double getCurrentRPM() {
        return measuredRPM;
    }

    public double getMeasuredRPM() {
        return measuredRPM;
    }

    public double getPower() {
        return power;
    }

    public double getError() {
        return error;
    }

    public double getBattery() {
        return battery;
    }

    public double getServoPosition() {
        return servoPosition;
    }

    public boolean isEnabled() {
        return enabled;
    }

    public boolean isReady() {
        return enabled
                && Math.abs(measuredRPM - TARGET_RPM) <= READY_TOLERANCE
                && Math.abs(targetRPM - TARGET_RPM) <= READY_TOLERANCE;
    }
}
