
package org.firstinspires.ftc.teamcode.pedro.Auto;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class HiveDetectorRed {

    public enum HiveState {
        UNKNOWN,
        UPRIGHT,
        FLIPPED
    }

    private static final int CAMERA_PIPELINE = 1;
    private static final int CAMERA_ALLIANCE = 2;
    private static final int TARGET_CLUSTER_ID = 30;

    private static final double FLIPPED_ROLL = 90.0;

    private final Limelight3A limelight;

    private double lastRoll = 0;
    private int lastClusterID = -1;
    private int lastTagCount = 0;

    private HiveState state = HiveState.UNKNOWN;

    public HiveDetectorRed(HardwareMap hardwareMap) {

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
                        TARGET_CLUSTER_ID,
                        0,
                        0,
                        0,
                        0,
                        0
                }
        );

        limelight.start();
    }

    public HiveState update() {

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            state = HiveState.UNKNOWN;
            return state;
        }

        double[] output = result.getPythonOutput();

        if (output == null || output.length < 8) {
            state = HiveState.UNKNOWN;
            return state;
        }

        lastClusterID = (int) output[0];
        lastTagCount = (int) output[1];
        lastRoll = output[7];

        if (lastClusterID != TARGET_CLUSTER_ID
                || lastTagCount < 1
                || !Double.isFinite(lastRoll)) {

            state = HiveState.UNKNOWN;
            return state;
        }

        if (Math.abs(lastRoll) >= FLIPPED_ROLL) {
            state = HiveState.FLIPPED;
        } else {
            state = HiveState.UPRIGHT;
        }

        return state;
    }

    public HiveState getState() {
        return state;
    }

    public double getLastRoll() {
        return lastRoll;
    }

    public int getLastClusterID() {
        return lastClusterID;
    }

    public int getLastTagCount() {
        return lastTagCount;
    }

    public void stop() {
        limelight.stop();
    }
}
