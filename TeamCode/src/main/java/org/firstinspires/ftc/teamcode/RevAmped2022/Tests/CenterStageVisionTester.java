package org.firstinspires.ftc.teamcode.RevAmped2022.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.RevAmped2022.Utils.sensors.PipelineBlueSide;
import org.firstinspires.ftc.teamcode.RevAmped2022.Utils.sensors.PipelineRedSide;
import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;

@Autonomous(group = "drive")
@Disabled
public class CenterStageVisionTester extends LinearOpMode {

    private OpenCvCamera webcam;
    private PipelineBlueSide blueSide;

    private PipelineRedSide redSide;
    @Override
    public void runOpMode() throws InterruptedException {
        try{

            SampleMecanumDrive drive = new SampleMecanumDrive(hardwareMap);
            // Camera Init
            int cameraMonitorViewId = hardwareMap.appContext.getResources().getIdentifier("cameraMonitorViewId", "id", hardwareMap.appContext.getPackageName());
            webcam = OpenCvCameraFactory.getInstance().createWebcam(hardwareMap.get(WebcamName.class, "webcam"), cameraMonitorViewId);
            webcam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener()
            {
                @Override
                public void onOpened()
                {
                    webcam.startStreaming(1280, 720, OpenCvCameraRotation.UPSIDE_DOWN);
                }
                @Override
                public  void  onError(int errorCode)
                {
                    RobotLog.vv("OpenCV error code", String.valueOf(errorCode));
                }
            });

            blueSide= new PipelineBlueSide();
            //redSide = new PipelineRedSide();
            webcam.setPipeline(blueSide);

            waitForStart();

            if (isStopRequested()) return;
            while (opModeIsActive() && !isStopRequested()) {
                telemetry.addData("position is ", blueSide.position);
                telemetry.update();
            }


        } catch (Exception e) {
            telemetry.addData("exception", e.getMessage());
            telemetry.update();
            RobotLog.vv("Exception:", e.getMessage());
        } finally {
           webcam.stopStreaming();
        }
    }
}
