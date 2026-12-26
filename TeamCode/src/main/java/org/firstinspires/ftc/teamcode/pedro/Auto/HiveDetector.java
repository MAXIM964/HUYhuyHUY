package org.firstinspires.ftc.teamcode.pedro.Auto;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class HiveDetector {

    public enum HiveState {
        UNKNOWN,
        UPRIGHT,
        FLIPPED
    }

    private static final int CAMERA_PIPELINE = 1;
    private static final int TARGET_CLUSTER_ID = 38;

    private static final int REQUIRED_FRAMES = 5;
    private static final double FLIPPED_ROLL = 90.0;

    private final Limelight3A limelight;

    private int uprightFrames = 0;
    private int flippedFrames = 0;

    private HiveState state = HiveState.UNKNOWN;

    public HiveDetector(HardwareMap hardwareMap) {

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );

        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(CAMERA_PIPELINE);

        limelight.updatePythonInputs(
                new double[]{1, 1, 30, 0, 0, 0, 0, 0}
        );

        limelight.start();
    }

    public HiveState update() {

        LLResult result = limelight.getLatestResult();

        if (result == null) {
            resetFrames();
            return state;
        }

        double[] output = result.getPythonOutput();

        if (output == null || output.length < 8) {
            resetFrames();
            return state;
        }

        int clusterID = (int) output[0];
        int tagCount = (int) output[1];
        double roll = output[7];

        if (clusterID != TARGET_CLUSTER_ID
                || tagCount < 1
                || !Double.isFinite(roll)) {

            resetFrames();
            return state;
        }

        if (Math.abs(roll) >= FLIPPED_ROLL) {

            flippedFrames++;
            uprightFrames = 0;

            if (flippedFrames >= REQUIRED_FRAMES) {
                state = HiveState.FLIPPED;
            }

        } else {

            uprightFrames++;
            flippedFrames = 0;

            if (uprightFrames >= REQUIRED_FRAMES) {
                state = HiveState.UPRIGHT;
            }
        }

        return state;
    }

    private void resetFrames() {
        uprightFrames = 0;
        flippedFrames = 0;
    }

    public HiveState getState() {
        return state;
    }

    public void stop() {
        limelight.stop();
    }
}