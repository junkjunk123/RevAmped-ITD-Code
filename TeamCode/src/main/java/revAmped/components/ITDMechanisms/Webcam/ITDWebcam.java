package revAmped.components.ITDMechanisms.Webcam;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.util.SerialNumber;


import java.net.InetAddress;
import java.util.List;

public class ITDWebcam extends Limelight3A {
    SampleDetection sampleDetection;

    public ITDWebcam(SerialNumber serialNumber, String name, InetAddress ipAddress) {
        super(serialNumber, name, ipAddress);
        setPollRateHz(100);
        sampleDetection = new SampleDetection(this);
    }

    public void detectBlueSamples() {
        pipelineSwitch(1); //TODO: Change Pipeline Numbers
        start();
    }

    public void detectRedSamples() {
        pipelineSwitch(2);
        start();
    }

    public void detectYellowSamples() {
        pipelineSwitch(3);
        start();
    }

    public void pause() {
        sampleDetection.reset();
    }
}
