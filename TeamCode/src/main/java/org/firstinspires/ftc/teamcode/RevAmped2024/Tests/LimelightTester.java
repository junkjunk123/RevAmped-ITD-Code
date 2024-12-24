package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import androidx.annotation.ColorRes;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFlipperServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam.ITDWebcam;

@TeleOp(name = "LimelightTester", group = "Test")
public class LimelightTester extends OpMode {
    private ITDWebcam webcam;
    private Limelight3A webcam1;
    private RobotRevampedITD robot;

    @Override
    public void init() {
        webcam = new ITDWebcam(hardwareMap, "webcam");
        webcam1 = hardwareMap.get(Limelight3A.class, "webcam");
        webcam.start(ITDWebcam.DetectionTarget.RedAndYellow);
        webcam1.pipelineSwitch(3);
        webcam1.start();
        robot = new RobotRevampedITD(this);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.WEBCAM_DETECTION);
    }

    @Override
    public void loop() {
        webcam.update();

        if (webcam.webcam.getLatestResult() != null && webcam.webcam.getLatestResult().isValid()) {
            telemetry.addData("color results", webcam.webcam.getLatestResult().getColorResults().size());

            for (LLResultTypes.ColorResult cr : webcam.webcam.getLatestResult().getColorResults()) {
                telemetry.addData("x",cr.getTargetXDegrees());
                telemetry.addData("y",cr.getTargetYDegrees());
            }

            telemetry.addData("distance",webcam.getDetectionVector().getMagnitude());
            telemetry.addData("theta",webcam.getDetectionVector().getNormalizedAngle());
        }

        telemetry.addData("magnitude",webcam.getDetectionVector().getMagnitude());
        telemetry.addData("theta",webcam.getDetectionVector().getNormalizedAngle());
        telemetry.update();
    }
}