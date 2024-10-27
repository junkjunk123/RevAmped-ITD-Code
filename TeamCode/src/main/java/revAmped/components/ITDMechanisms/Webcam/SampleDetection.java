package revAmped.components.ITDMechanisms.Webcam;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.AnalogInput;

import java.util.List;

public class SampleDetection {
    private final ITDWebcam webcam;
    private volatile List<LLResultTypes.ColorResult> yellowResult;
    private volatile List<LLResultTypes.ColorResult> redResult;
    private volatile List<LLResultTypes.ColorResult> blueResult;

    private enum DetectionState {
        NULL,
        YELLOW,
        RED,
        BLUE
    }

    public volatile DetectionState detectionState = DetectionState.NULL;

    public SampleDetection (ITDWebcam webcam) {
        this.webcam = webcam;
    }

    public void reset() {
        webcam.pause();
        detectionState = DetectionState.NULL;
    }

    public void BlueAllianceFindOptimalSample() {
        detectionState = DetectionState.NULL;
        webcam.detectYellowSamples();
        if (webcam.getLatestResult().getColorResults() != null) {
            yellowResult = webcam.getLatestResult().getColorResults();
            detectionState = DetectionState.YELLOW;
            
        } else {
            blueResult = webcam.getLatestResult().getColorResults();
            detectionState = DetectionState.BLUE;

            for (LLResultTypes.ColorResult colorResult : blueResult) {

            }
        }
    }

    public void BlueAllianceFindOptimalSample(AnalogInput distanceSensor) {}
    public void RedAllianceFindOptimalSample() {}
    public void RedAllianceFindOptimalSample(AnalogInput distanceSensor) {}
}
