package org.firstinspires.ftc.teamcode.pedro.Turels;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Configurable
public class TR {

    // HIVE
    public static double HIVE1_X = 58;
    public static double HIVE1_Y = 53;

    public static double HIVE2_X = 58;
    public static double HIVE2_Y = 87;

    public static double SWITCH_MARGIN = 0.0;

    // ODOMETRY
    public static double ANGLE_OFFSET = 5;
    public static double ANGLE_SIGN = 1.0;

    public static double X_COMPENSATION = 0.2;
    public static double MAX_X_SHIFT = 10.0;

    // LIMELIGHT
    public static int CAMERA_PIPELINE = 1;
    public static int TARGET_CLUSTER_ID = 38;

    public static double CAMERA_PITCH = 30.0;
    public static int CAMERA_ALLIANCE = 1;

    public static double CAMERA_GAIN = 0.8;
    public static double CAMERA_ANGLE_SIGN = 2.0;
    public static double CAMERA_TX_OFFSET = 0.0;
    public static double MAX_CAMERA_CORRECTION = 25.0;

    public static double CAMERA_FILTER = 0.12;
    public static double CAMERA_MAX_SPEED = 35.0;
    public static double CAMERA_DEADZONE = 0.4;

    // TURRET SMOOTHING
    public static double TURRET_MAX_SPEED = 300.0;
    public static double CAMERA_LOST_SPEED = 50.0;

    // PANELS
    public static double PANELS_INTERVAL = 0.2;

    // ROBOT DATA
    public static double robotX;
    public static double robotY;
    public static double robotHeading;

    // ANGLES
    public static double fieldBearing;
    public static double relativeAngle;
    public static double odometryAngle;
    public static double correctedAngle;
    public static double smoothedTurretAngle;

    // CAMERA DATA
    public static double cameraTx;
    public static double filteredCameraTx;
    public static double cameraCorrection;
    public static double appliedCameraCorrection;
    public static double cameraRange;

    // DISTANCES
    public static double distanceHive1;
    public static double distanceHive2;

    // DYNAMIC TARGET
    public static double horizontalDistanceX;
    public static double xShift;

    public static double originalTargetX;
    public static double targetXDynamic;
    public static double targetYDynamic;

    // TURRET DATA
    public static double currentAngle;
    public static double targetAngle;
    public static double turretError;

    // DETECTION
    public static int selectedHive = 1;
    public static int detectedTagID = -1;
    public static int detectedTagCount = 0;

    public static boolean cameraVisible;
    public static boolean cameraActive;
    public static boolean targetTagVisible;

    private final Turret turret;
    private final Limelight3A limelight;

    private final TelemetryManager panelsTelemetry =
            PanelsTelemetry.INSTANCE.getTelemetry();

    private final ElapsedTime panelsTimer = new ElapsedTime();
    private final ElapsedTime cameraTimer = new ElapsedTime();
    private final ElapsedTime turretTimer = new ElapsedTime();

    private boolean centerMode = false;
    private boolean lastY = false;

    private boolean cameraFilterInitialized = false;
    private boolean turretAngleInitialized = false;

    public TR(HardwareMap hardwareMap) {

        turret = new Turret(hardwareMap);

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );

        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(CAMERA_PIPELINE);

        limelight.updatePythonInputs(
                new double[]{
                        1,
                        CAMERA_ALLIANCE,
                        CAMERA_PITCH,
                        0,
                        0,
                        0,
                        0,
                        0
                }
        );

        limelight.start();

        panelsTimer.reset();
        cameraTimer.reset();
        turretTimer.reset();
    }

    private double wrapAngle(double angle) {

        while (angle > 180.0) {
            angle -= 360.0;
        }

        while (angle <= -180.0) {
            angle += 360.0;
        }

        return angle;
    }

    private double moveTowards(
            double current,
            double target,
            double maxChange
    ) {

        double difference = target - current;

        if (Math.abs(difference) <= maxChange) {
            return target;
        }

        return current
                + Math.signum(difference) * maxChange;
    }

    private double calculateDistance(
            double x1,
            double y1,
            double x2,
            double y2
    ) {

        return Math.hypot(
                x2 - x1,
                y2 - y1
        );
    }

    private void selectHive(Pose pose) {

        distanceHive1 = calculateDistance(
                pose.x(),
                pose.y(),
                HIVE1_X,
                HIVE1_Y
        );

        distanceHive2 = calculateDistance(
                pose.x(),
                pose.y(),
                HIVE2_X,
                HIVE2_Y
        );

        if (selectedHive == 1) {

            if (distanceHive2 + SWITCH_MARGIN < distanceHive1) {
                selectedHive = 2;
            }

        } else {

            if (distanceHive1 + SWITCH_MARGIN < distanceHive2) {
                selectedHive = 1;
            }
        }
    }

    private double calculateDynamicTargetX(double hiveX) {

        horizontalDistanceX = robotX - hiveX;

        xShift = horizontalDistanceX * X_COMPENSATION;

        xShift = Math.max(
                -MAX_X_SHIFT,
                Math.min(MAX_X_SHIFT, xShift)
        );

        return hiveX + xShift;
    }

    private double calculateOdometryAngle(Pose pose) {

        double targetX;
        double targetY;

        if (selectedHive == 1) {
            targetX = HIVE1_X;
            targetY = HIVE1_Y;
        } else {
            targetX = HIVE2_X;
            targetY = HIVE2_Y;
        }

        robotX = pose.x();
        robotY = pose.y();

        robotHeading = Math.toDegrees(pose.heading());

        originalTargetX = targetX;

        targetXDynamic = calculateDynamicTargetX(targetX);
        targetYDynamic = targetY;

        fieldBearing = Math.toDegrees(
                Math.atan2(
                        targetYDynamic - robotY,
                        targetXDynamic - robotX
                )
        );

        relativeAngle = wrapAngle(
                fieldBearing - robotHeading
        );

        return (relativeAngle - ANGLE_OFFSET) * ANGLE_SIGN;
    }

    private void updateCamera() {

        cameraVisible = false;
        cameraActive = false;
        targetTagVisible = false;

        cameraCorrection = 0.0;
        cameraTx = 0.0;
        cameraRange = 0.0;

        detectedTagID = -1;
        detectedTagCount = 0;

        LLResult result = limelight.getLatestResult();

        if (result == null) {
            cameraFilterInitialized = false;
            return;
        }

        double[] pythonOutput = result.getPythonOutput();

        if (pythonOutput == null || pythonOutput.length < 8) {
            cameraFilterInitialized = false;
            return;
        }

        int clusterID = (int) pythonOutput[0];
        int tagCount = (int) pythonOutput[1];

        if (clusterID != TARGET_CLUSTER_ID || tagCount < 1) {
            cameraFilterInitialized = false;
            return;
        }

        double bearing = pythonOutput[3];
        double range = pythonOutput[2];

        if (!Double.isFinite(bearing)
                || !Double.isFinite(range)) {
            cameraFilterInitialized = false;
            return;
        }

        cameraVisible = true;
        cameraActive = true;
        targetTagVisible = true;

        detectedTagID = clusterID;
        detectedTagCount = tagCount;

        cameraTx = bearing;
        cameraRange = range;

        if (!cameraFilterInitialized) {

            filteredCameraTx = cameraTx;
            cameraFilterInitialized = true;

        } else {

            filteredCameraTx +=
                    (cameraTx - filteredCameraTx) * CAMERA_FILTER;
        }

        double error = filteredCameraTx - CAMERA_TX_OFFSET;

        if (Math.abs(error) < CAMERA_DEADZONE) {
            error = 0.0;
        }

        cameraCorrection =
                CAMERA_ANGLE_SIGN * error * CAMERA_GAIN;

        cameraCorrection = Math.max(
                -MAX_CAMERA_CORRECTION,
                Math.min(MAX_CAMERA_CORRECTION, cameraCorrection)
        );
    }

    public void update(Pose robotPose, boolean yButton) {

        if (yButton && !lastY) {
            centerMode = !centerMode;
        }

        lastY = yButton;

        double dt = Math.max(
                0.001,
                Math.min(turretTimer.seconds(), 0.05)
        );

        turretTimer.reset();

        double cameraDt = Math.max(
                0.001,
                Math.min(cameraTimer.seconds(), 0.05)
        );

        cameraTimer.reset();

        if (centerMode) {

            correctedAngle = 0.0;
            appliedCameraCorrection = 0.0;

        } else {

            selectHive(robotPose);

            odometryAngle = calculateOdometryAngle(robotPose);

            updateCamera();

            if (cameraVisible) {

                appliedCameraCorrection = moveTowards(
                        appliedCameraCorrection,
                        cameraCorrection,
                        CAMERA_MAX_SPEED * cameraDt
                );

            } else {

                appliedCameraCorrection = moveTowards(
                        appliedCameraCorrection,
                        0.0,
                        CAMERA_LOST_SPEED * cameraDt
                );
            }

            correctedAngle =
                    odometryAngle + appliedCameraCorrection;
        }

        if (!turretAngleInitialized) {

            smoothedTurretAngle = correctedAngle;
            turretAngleInitialized = true;

        } else {

            smoothedTurretAngle = moveTowards(
                    smoothedTurretAngle,
                    correctedAngle,
                    TURRET_MAX_SPEED * dt
            );
        }

        turret.setAngle(smoothedTurretAngle);
        turret.write();

        currentAngle = turret.getCurrentAngle();
        targetAngle = turret.getTargetAngle();
        turretError = targetAngle - currentAngle;
    }

    public void debug(Telemetry telemetry) {

        if (panelsTimer.seconds() < PANELS_INTERVAL) {
            return;
        }

        turret.addEncoderTelemetry(telemetry);

//        panelsTelemetry.debug(
//                "========== TURRET MODE ==========",
//                "Center Mode: " + centerMode,
//                "Selected Hive: " + selectedHive,
//
//                "========== ODOMETRY ==========",
//                "Robot X: " + robotX,
//                "Robot Y: " + robotY,
//                "Robot Heading: " + robotHeading,
//                "Distance Hive 1: " + distanceHive1,
//                "Distance Hive 2: " + distanceHive2,
//                "Field Bearing: " + fieldBearing,
//                "Relative Angle: " + relativeAngle,
//                "Odometry Angle: " + odometryAngle,
//
//                "========== LIMELIGHT ==========",
//                "Pipeline: " + CAMERA_PIPELINE,
//                "Cluster Visible: " + cameraVisible,
//                "Cluster ID: " + detectedTagID,
//                "Detected Tags: " + detectedTagCount,
//                "Cluster Bearing: " + cameraTx,
//                "Filtered Bearing: " + filteredCameraTx,
//                "Cluster Range: " + cameraRange,
//                "Camera Correction: " + cameraCorrection,
//                "Applied Correction: " + appliedCameraCorrection,
//
//                "========== FINAL TARGET ==========",
//                "Final Angle: " + correctedAngle,
//                "Smoothed Angle: " + smoothedTurretAngle,
//                "Current Angle: " + currentAngle,
//                "Target Angle: " + targetAngle,
//                "Turret Error: " + turretError,
//
//                "========== ANALOG INPUTS ==========",
//                "STL Voltage: " + turret.getVoltage1(),
//                "STR Voltage: " + turret.getVoltage2(),
//                "STL ADC Max: " + turret.getAdcMax1(),
//                "STR ADC Max: " + turret.getAdcMax2(),
//                "STL Raw Angle: " + turret.getRawAngle1(),
//                "STR Raw Angle: " + turret.getRawAngle2(),
//                "STL Delta: " + turret.getDeltaServo1(),
//                "STR Delta: " + turret.getDeltaServo2(),
//                "STL Turret Angle: " + turret.getSensorAngle1(),
//                "STR Turret Angle: " + turret.getSensorAngle2(),
//                "Sensor Difference: " + turret.getSensorDifference(),
//
//                "========== MOTOR ==========",
//                "Motor Output Enabled: " + Turret.ENABLE_MOTOR_OUTPUT,
//                "CR Power: " + turret.getPower(),
//                "Feedback Valid: " + turret.sensorsValid(),
//                "Ready: " + turret.ready()
//        );

        panelsTelemetry.update(telemetry);

        panelsTimer.reset();
    }

    public boolean ready() {
        return turret.ready();
    }

    public boolean isCenterMode() {
        return centerMode;
    }

    public Turret getTurret() {
        return turret;
    }

    public void stop() {
        turret.stop();
        limelight.stop();
    }
}