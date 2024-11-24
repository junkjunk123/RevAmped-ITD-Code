package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.UltrasonicSensor;

import java.util.List;

import revAmped.components.Hardware.HwUltrasonicSensor;

public class SampleDetection {
    private final ITDWebcam webcam;
    private volatile List<LLResultTypes.ColorResult> yellowResult;
    private volatile List<LLResultTypes.ColorResult> redResult;
    private volatile List<LLResultTypes.ColorResult> blueResult;
    private HwUltrasonicSensor ultrasonicSensor;

    private enum DetectionState {
        NULL,
        YELLOW,
        RED,
        BLUE
    }

    public volatile DetectionState detectionState = DetectionState.NULL;

    public SampleDetection (ITDWebcam webcam, HwUltrasonicSensor ultrasonicSensor) {
        this.webcam = webcam;
    }

    public void reset() {
        webcam.pause();
        detectionState = DetectionState.NULL;
    }

    public void FindOptimalBlueSample() {
        detectionState = DetectionState.NULL;
        webcam.detectYellowSamples();

        if (webcam.getLatestResult().getColorResults() != null) {
            blueResult = webcam.getLatestResult().getColorResults();
            detectionState = DetectionState.BLUE;
        }
    }

    public void FindOptimalYellowSample() {
        detectionState = DetectionState.NULL;
        webcam.detectYellowSamples();

        if (webcam.getLatestResult().getColorResults() != null) {
            yellowResult = webcam.getLatestResult().getColorResults();
            detectionState = DetectionState.YELLOW;
        }
    }

    public void FindOptimalRedSample() {
        detectionState = DetectionState.NULL;
        webcam.detectRedSamples();

        if (webcam.getLatestResult().getColorResults() != null) {
            blueResult = webcam.getLatestResult().getColorResults();
            detectionState = DetectionState.RED;
        }
    }
}
