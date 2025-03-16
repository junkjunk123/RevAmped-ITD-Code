package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import androidx.annotation.ColorRes;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFlipperServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam.ITDWebcam;

import revAmped.components.MathUtil.MovingAverage;

@Disabled
@TeleOp(name = "LimelightTester", group = "Test")
public class LimelightTester extends OpMode {
    private ITDWebcam webcam;
    private Limelight3A webcam1;
    private RobotRevampedITD robot;
    private MovingAverage theta_average;
    private MovingAverage distance_average;
    private double theta_maximum = -1000;
    private double theta_minimum = 1000;
    private double distance_minimum = 1000;
    private double distance_maximum = 1000;
    private double currentTheta = 0;
    private double currentMagnitude = 0;

    @Override
    public void init() {
        webcam = new ITDWebcam(hardwareMap, "webcam");
        webcam.start(ITDWebcam.DetectionTarget.RedAndYellow);
        theta_average = new MovingAverage(300);
        distance_average = new MovingAverage(300);
    }

    @Override
    public void loop() {
        webcam.update();

        if (webcam.webcam.getLatestResult() != null && webcam.webcam.getLatestResult().isValid()) {
            telemetry.addData("color results", webcam.webcam.getLatestResult().getColorResults().size());

            currentTheta = Math.toDegrees(webcam.getDetectionVector().getNormalizedAngle());
            currentMagnitude = webcam.getDetectionVector().getMagnitude();

            distance_average.addData(currentMagnitude);
            theta_average.addData(currentTheta);

            telemetry.addData("distance",currentMagnitude);
            telemetry.addData("theta",currentTheta);

            if (currentTheta > theta_maximum) {
                theta_maximum = currentTheta;
            }

            if (currentTheta < theta_minimum) {
                theta_minimum = currentTheta;
            }

            if (currentMagnitude < distance_minimum) {
                distance_minimum = currentMagnitude;
            }

            if (currentMagnitude > distance_maximum) {
                distance_maximum = currentMagnitude;
            }

            telemetry.addData("distance_max",distance_maximum);
            telemetry.addData("distance_min",distance_minimum);
            telemetry.addData("theta_max",theta_maximum);
            telemetry.addData("theta_min",theta_minimum);
            telemetry.addData("distance_average",distance_average.getMovingAverageForNum());
            telemetry.addData("theta_average",theta_average.getMovingAverageForNum());

            try {
                Thread.sleep(100);
            } catch (InterruptedException e) {
                throw new RuntimeException(e);
            }
        }

        if (theta_average.isCompleted()) {
            telemetry.update();
        }
    }
}