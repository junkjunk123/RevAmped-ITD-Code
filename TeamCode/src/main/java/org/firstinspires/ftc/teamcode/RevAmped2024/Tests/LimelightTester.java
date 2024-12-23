package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam.ITDWebcam;

@TeleOp(name = "LidarSensorTester", group = "Test")
public class LimelightTester extends OpMode {
    private ITDWebcam webcam;

    @Override
    public void init() {
        webcam = new ITDWebcam(hardwareMap, "webcam",0.1,0.1);
    }

    @Override
    public void loop() {
        telemetry.addData("targetXDegrees",webcam.getResults().getTargetXDegrees());
        telemetry.addData("targetYDegrees",webcam.getResults().getTargetYDegrees());
        telemetry.addData("distance",webcam.getDetectionVector().getMagnitude());
        telemetry.addData("theta",webcam.getDetectionVector().getTheta());
    }
}
