package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.SerialNumber;


import java.net.InetAddress;

import revAmped.components.Hardware.HwDevice;
import revAmped.components.Hardware.HwUltrasonicSensor;

public class ITDWebcam extends HwDevice {
    private final Limelight3A camera;
    private SampleDetection sampleDetection;
    private final double sampleWidth = 0;
    private final double focalLength;

    /**
     * @param focalLength distance of a stationary sample to the camera multiplied by its width in pixels divided by width in inches
     */

    public ITDWebcam(HardwareMap hardwareMap, String id, double focalLength, HwUltrasonicSensor ultrasonicSensor) {
        super(id);
        camera = hardwareMap.get(Limelight3A.class, id);
        camera.setPollRateHz(100);
        sampleDetection = new SampleDetection(this, ultrasonicSensor);
        this.focalLength = focalLength;
    }

    public void detectBlueSamples() {
        camera.pipelineSwitch(1); //TODO: Change Pipeline Numbers
        camera.start();
    }

    public void detectRedSamples() {
        camera.pipelineSwitch(2);
        camera.start();
    }

    public void detectYellowSamples() {
        camera.pipelineSwitch(3);
        camera.start();
    }

    public void pause() {
        sampleDetection.reset();
    }

    public LLResult getLatestResult() {
        return camera.getLatestResult();
    }

    public double calculateDistance(int pixels) {
        return sampleWidth*focalLength/pixels;
    }

    @Override
    public void update() {

    }
}
