package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.util.SerialNumber;


import java.net.InetAddress;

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
