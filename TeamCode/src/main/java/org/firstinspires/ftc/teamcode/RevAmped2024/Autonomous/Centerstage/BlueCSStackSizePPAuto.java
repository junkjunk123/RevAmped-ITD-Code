package org.firstinspires.ftc.teamcode.RevAmped2024.Autonomous.Centerstage;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.RevAmped2024.Utils.sensors.PipelineBlueStackSide;
import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;
import org.firstinspires.ftc.teamcode.roadrunner.purepursuit.geometry.Pose;
import org.firstinspires.ftc.teamcode.roadrunner.purepursuit.path.PPpath;
import org.firstinspires.ftc.teamcode.roadrunner.purepursuit.path.PPpathPoint;
import org.firstinspires.ftc.teamcode.roadrunner.trajectorysequence.TrajectorySequence;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;

import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;


@Autonomous(group = "drive")
@Disabled
public class BlueCSStackSizePPAuto extends LinearOpMode {
    private RobotRevAmpedCS robot;
    private OpenCvCamera webcam;
    public static final double slowDownTurnRadians = Math.toRadians(8);
    public static final double slowDownTurnAmount = 3.0; //inches
    public static final double followDistance = 1.0; //inches

    private PipelineBlueStackSide blueSide;

    public int target = 0;
    public int targeth = 0;

    private enum Door {
        CLOSE,
        OPEN,
    }
/*
    PPpathPoint startpoint;
    PPpath park_to_mark_mid;*/
    PPpathPoint mark_mid;
    PPpathPoint pixel_stack;
    PPpath mid_mark_to_stack;
    TrajectorySequence   park_to_mark_mid;
    TrajectorySequence   spline_trajectory;
    PPpathPoint backdrop_side;
    PPpathPoint drop_mid;

    PPpathPoint stack_to_backdrop_stackside;
    PPpathPoint stack_to_backdrop_backside;
    PPpathPoint drop_point;
    PPpath stack_to_backdrop_side;

    PPpathPoint park_near;
    PPpath drop_to_park_near;


    private enum State {
        PARK_TO_MARK,
        //MARK_TO_PARK,
        MARK_TO_STACK,
        MARK_TO_STACK_1,
        STACK_TO_BACKDROP_SIDE,
        PARK_TO_BACKDROP,
        BACKDROP_TO_PARK,
        PARK,
        IDLE,
        WAIT0,
        WAIT1,
        WAIT2,
        WAIT3,
        WAIT4,
        WAIT5,
        WAIT6,
        WAIT7,
        WAIT8,
        WAIT9,
        DROP_PURPLE_PIXEL,
        DROP_CYCLE_ONTO_BACKDROP,
        GO_GET_CYCLE,
        STACK_TO_PARK_1,
        PARK_TO_BACK_DROP_1,
    }

    State currentState = State.IDLE;
    boolean isPathPlanning = false;
    String pos = "MID";
    boolean isCycle = false; // update to true after get cycle


    @Override
    public void runOpMode() throws InterruptedException {
        try {
            if (!isPathPlanning) {
                robot = new RobotRevAmpedCS(this);
            } else {
                robot = null;
            }
            SampleMecanumDrive drive = new SampleMecanumDrive(hardwareMap);

//            // Camera Init
            int cameraMonitorViewId = hardwareMap.appContext.getResources().getIdentifier("cameraMonitorViewId", "id", hardwareMap.appContext.getPackageName());
            webcam = OpenCvCameraFactory.getInstance().createWebcam(hardwareMap.get(WebcamName.class, "webcam"), cameraMonitorViewId);
            webcam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
                @Override
                public void onOpened() {
                    webcam.startStreaming(1280, 720, OpenCvCameraRotation.UPSIDE_DOWN);
                }

                @Override
                public void onError(int errorCode) {
                    RobotLog.vv("OpenCV error code", String.valueOf(errorCode));
                }
            });

            //setup default value for pathplaning
            boolean isRed = false ;
            double waitToBackDropSec = 0.0;
            String parking = "Near";
            boolean isParkNear = false, isParkFar = false, isParkMid = true;
            boolean skipCycle = false;

            telemetry.addData("Red Alliance?", isRed);
            telemetry.addData("Wait to go to BackDrop (second): ", waitToBackDropSec);
            telemetry.addData("Park ", parking);
            telemetry.addData("Skip Cycle ?", skipCycle);
            telemetry.addData("Mode", "waiting for start");
            telemetry.update();

            try {
                if (!isRed) {
                    blueSide = new PipelineBlueStackSide();
                    webcam.setPipeline(blueSide);

                    Pose2d startPose = new Pose2d(-39, 65, Math.toRadians(90));
                    drive.setPoseEstimate(startPose);

                    //startpoint = new PPpathPoint(-39, 65);

                    //blue
                    park_to_mark_mid = drive.trajectorySequenceBuilder(startPose).setReversed(true)
                            .lineToLinearHeading(new Pose2d(-37, 38, Math.toRadians(180)))
                            .build();

                    mark_mid = new PPpathPoint(-37, 38);

                    /*park_to_mark_mid = new PPpath();
                    park_to_mark_mid.addPoint(startpoint);
                    park_to_mark_mid.addPoint(mark_mid);
                    park_to_mark_mid.constantHeading(Math.toRadians(90));*/

                    //blue
                    pixel_stack = new PPpathPoint(-56.75, 39);

                    mid_mark_to_stack = new PPpath();
                    mid_mark_to_stack.addPoint(mark_mid);
                    mid_mark_to_stack.addPoint(pixel_stack);
                    mid_mark_to_stack.constantHeading(Math.toRadians(180));

                    stack_to_backdrop_stackside = new PPpathPoint(-37, 62.5);
                    stack_to_backdrop_backside = new PPpathPoint(25, 62.5);
                    drop_point = new PPpathPoint(50.75, 38);

                    stack_to_backdrop_side = new PPpath();
                    stack_to_backdrop_side.addPoint(pixel_stack);
                    stack_to_backdrop_side.addPoint(stack_to_backdrop_stackside);
                    stack_to_backdrop_side.addPoint(stack_to_backdrop_backside);
                    stack_to_backdrop_side.addPoint(drop_point);
                    stack_to_backdrop_side.constantHeading(Math.toRadians(180));

                    park_near = new PPpathPoint(48.3, 64);
                    drop_to_park_near = new PPpath();
                    drop_to_park_near.addPoint(drop_point);
                    drop_to_park_near.addPoint(park_near);
                    drop_to_park_near.constantHeading(Math.toRadians(180));
                                        //blue
                }
                if (!isPathPlanning) {
                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                    robot.slides.resetPosition();
                }

            } catch (Exception e) {
                telemetry.addData("exception", e.getMessage());
                telemetry.update();
                RobotLog.vv("Exception in create trajectory:", e.getMessage());
            }
            //wait time
            ElapsedTime waitTimer1 = new ElapsedTime();
            ElapsedTime overallTimer = new ElapsedTime();
            if (!isPathPlanning) {
                robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                robot.hslides.resetPosition();
            }
            waitForStart();
            overallTimer.reset();

            pos = "MID";
            if (isStopRequested()) return;

            waitTimer1.reset();
            currentState = State.PARK_TO_MARK;

            while (opModeIsActive() && !isStopRequested()) {
                Pose2d current = drive.getPoseEstimate();
                switch (currentState) {
                    case WAIT0:
                        drive.followTrajectorySequenceAsync(park_to_mark_mid);
                        currentState = State.PARK_TO_MARK;
                        waitTimer1.reset();
                        break;
                    case PARK_TO_MARK:
                        //slowly push out purple pixel here
                        if (!drive.isBusy()) {
                            if(!isPathPlanning && !isRed) {
                                robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLELEFTOUT);
                            }else if (!isPathPlanning && isRed){
                                robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLERIGHTOUT);
                            }
                            mid_mark_to_stack.update(new Pose(current.getX(), current.getY(), current.getHeading()));
                            currentState = State.MARK_TO_STACK;
                            waitTimer1.reset();
                        }
                        break;
                    case MARK_TO_STACK:
                        mid_mark_to_stack.update(new Pose(current.getX(), current.getY(), current.getHeading()));
                        {
                            PPpathPoint point = mid_mark_to_stack.getFirstUnpassedPoint();
                            spline_trajectory = drive.trajectorySequenceBuilder(current).setReversed(true)
                                    .splineTo(new Vector2d(point.x, point.y), current.getHeading()).build();
                            drive.followTrajectorySequenceAsync(spline_trajectory);
                        }
                        if(waitTimer1.milliseconds() >= 1000) {
                            robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_TOP);
                            robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_TOP);
                            robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
                            waitTimer1.reset();
                            currentState = State.MARK_TO_STACK_1;
                        }
                        break;
                    case MARK_TO_STACK_1:
                        mid_mark_to_stack.update(new Pose(current.getX(), current.getY(), current.getHeading()));
                    {
                        PPpathPoint point = mid_mark_to_stack.getFirstUnpassedPoint();
                        spline_trajectory = drive.trajectorySequenceBuilder(current).setReversed(true)
                                .splineTo(new Vector2d(point.x, point.y), current.getHeading()).build();
                        drive.followTrajectorySequenceAsync(spline_trajectory);
                    }
                    if(isPathPlanning || (waitTimer1.milliseconds() >= 2500 && waitTimer1.milliseconds() < 2500)) {
                            if (!isPathPlanning) {
                                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                            }
                        }
                        if ((isPathPlanning && waitTimer1.milliseconds() >= 2500) ||
                                (!isPathPlanning && (robot.intakeSensor.getVoltage() < 2.0 || waitTimer1.milliseconds() > 5000))) {
                            waitTimer1.reset();
                            stack_to_backdrop_side.update(new Pose(current.getX(), current.getY(), current.getHeading()));
                            currentState = State.STACK_TO_BACKDROP_SIDE;
                        }
                        break;
                    case STACK_TO_BACKDROP_SIDE:
                        stack_to_backdrop_side.update(new Pose(current.getX(), current.getY(), current.getHeading()));
                        {
                            PPpathPoint point = stack_to_backdrop_side.getFirstUnpassedPoint();
                            spline_trajectory = drive.trajectorySequenceBuilder(current).setReversed(true)
                                .splineTo(new Vector2d(point.x, point.y), current.getHeading()).build();
                            drive.followTrajectorySequenceAsync(spline_trajectory);
                        }
                        if(waitTimer1.milliseconds() >= 100) {
                            robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_MIDDLE);
                            robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                            waitTimer1.reset();
                            currentState = State.WAIT1;
                        }
                        break;
                    case WAIT1:
                        stack_to_backdrop_side.update(new Pose(current.getX(), current.getY(), current.getHeading()));
                    {
                        PPpathPoint point = stack_to_backdrop_side.getFirstUnpassedPoint();
                        spline_trajectory = drive.trajectorySequenceBuilder(current).setReversed(true)
                                .splineTo(new Vector2d(point.x, point.y), current.getHeading()).build();
                        drive.followTrajectorySequenceAsync(spline_trajectory);
                    }
                        if(waitTimer1.milliseconds() >= 50) {
                            robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                            waitTimer1.reset();
                            currentState = State.WAIT2;
                        }
                        break;
                    case WAIT2:
                        stack_to_backdrop_side.update(new Pose(current.getX(), current.getY(), current.getHeading()));
                    {
                        PPpathPoint point = stack_to_backdrop_side.getFirstUnpassedPoint();
                        spline_trajectory = drive.trajectorySequenceBuilder(current).setReversed(true)
                                .splineTo(new Vector2d(point.x, point.y), current.getHeading()).build();
                        drive.followTrajectorySequenceAsync(spline_trajectory);
                    }
                        if(waitTimer1.milliseconds() >= 150) {
                            robot.intake.setPower(-0.1f);
                            waitTimer1.reset();
                            currentState = State.WAIT3;
                        }
                        break;
                    case WAIT3:
                        stack_to_backdrop_side.update(new Pose(current.getX(), current.getY(), current.getHeading()));
                    {
                        PPpathPoint point = stack_to_backdrop_side.getFirstUnpassedPoint();
                        spline_trajectory = drive.trajectorySequenceBuilder(current).setReversed(true)
                                .splineTo(new Vector2d(point.x, point.y), current.getHeading()).build();
                        drive.followTrajectorySequenceAsync(spline_trajectory);
                    }
                        if(waitTimer1.milliseconds() >= 250) {
                            robot.intake.setPower(-0.1f);
                            waitTimer1.reset();
                            currentState = State.WAIT4;
                        }
                        break;
                    case WAIT4:
                        stack_to_backdrop_side.update(new Pose(current.getX(), current.getY(), current.getHeading()));
                    {
                        PPpathPoint point = stack_to_backdrop_side.getFirstUnpassedPoint();
                        spline_trajectory = drive.trajectorySequenceBuilder(current).setReversed(true)
                                .splineTo(new Vector2d(point.x, point.y), current.getHeading()).build();
                        drive.followTrajectorySequenceAsync(spline_trajectory);
                    }
                        if(waitTimer1.milliseconds() >= 100) {
                            robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DEPO);
                            robot.intake.setPower(1f);
                            waitTimer1.reset();
                            currentState = State.WAIT5;
                        }
                        break;
                    case WAIT5:
                        stack_to_backdrop_side.update(new Pose(current.getX(), current.getY(), current.getHeading()));
                    {
                        PPpathPoint point = stack_to_backdrop_side.getFirstUnpassedPoint();
                        spline_trajectory = drive.trajectorySequenceBuilder(current).setReversed(true)
                                .splineTo(new Vector2d(point.x, point.y), current.getHeading()).build();
                        drive.followTrajectorySequenceAsync(spline_trajectory);
                    }
                        if(waitTimer1.milliseconds() >= 150) {
                            robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_OPEN);
                            waitTimer1.reset();
                            currentState = State.WAIT6;
                        }
                        break;
                    case WAIT6:
                        stack_to_backdrop_side.update(new Pose(current.getX(), current.getY(), current.getHeading()));
                    {
                        PPpathPoint point = stack_to_backdrop_side.getFirstUnpassedPoint();
                        spline_trajectory = drive.trajectorySequenceBuilder(current).setReversed(true)
                                .splineTo(new Vector2d(point.x, point.y), current.getHeading()).build();
                        drive.followTrajectorySequenceAsync(spline_trajectory);
                    }
                        if(waitTimer1.milliseconds() >= 100) {
                            robot.intake.setPower(0f);
                            waitTimer1.reset();
                            currentState = State.WAIT7;
                        }
                        break;
                    case WAIT7:
                        stack_to_backdrop_side.update(new Pose(current.getX(), current.getY(), current.getHeading()));
                    {
                        PPpathPoint point = stack_to_backdrop_side.getFirstUnpassedPoint();
                        spline_trajectory = drive.trajectorySequenceBuilder(current).setReversed(true)
                                .splineTo(new Vector2d(point.x, point.y), current.getHeading()).build();
                        drive.followTrajectorySequenceAsync(spline_trajectory);
                    }
                        if(waitTimer1.milliseconds() >= 100) {
                            robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_CLOSE);
                            robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_CLOSE);
                            waitTimer1.reset();
                            currentState = State.WAIT8;
                        }
                        break;
                    case WAIT8:
                        stack_to_backdrop_side.update(new Pose(current.getX(), current.getY(), current.getHeading()));
                    {
                        PPpathPoint point = stack_to_backdrop_side.getFirstUnpassedPoint();
                        spline_trajectory = drive.trajectorySequenceBuilder(current).setReversed(true)
                                .splineTo(new Vector2d(point.x, point.y), current.getHeading()).build();
                        drive.followTrajectorySequenceAsync(spline_trajectory);
                    }
                        if(waitTimer1.milliseconds() >= 100) {
                            robot.intake.setPower(0f);
                            robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                            waitTimer1.reset();
                            currentState = State.DROP_CYCLE_ONTO_BACKDROP;
                        }
                        break;
                    case DROP_CYCLE_ONTO_BACKDROP:
                        stack_to_backdrop_side.update(new Pose(current.getX(), current.getY(), current.getHeading()));
                    {
                        PPpathPoint point = stack_to_backdrop_side.getFirstUnpassedPoint();
                        spline_trajectory = drive.trajectorySequenceBuilder(current).setReversed(true)
                                .splineTo(new Vector2d(point.x, point.y), current.getHeading()).build();
                        drive.followTrajectorySequenceAsync(spline_trajectory);
                    }
                        if(stack_to_backdrop_side.isComplete()){
                            waitTimer1.reset();
                            currentState = State.WAIT9;
                        }
                        break;
                    case WAIT9:
                        if(!isPathPlanning){
                            robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                            robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
                        }
                        if (waitTimer1.milliseconds() >= 1000) {
                            {
                                PPpathPoint point = drop_to_park_near.getFirstUnpassedPoint();
                                spline_trajectory = drive.trajectorySequenceBuilder(current).setReversed(true)
                                        .splineTo(new Vector2d(point.x, point.y), current.getHeading()).build();
                                drive.followTrajectorySequenceAsync(spline_trajectory);
                            }
                            if (drop_to_park_near.isComplete()) {
                                waitTimer1.reset();
                                currentState = State.PARK;
                            }
                        }
                        break;
                    case GO_GET_CYCLE:
                        isCycle = true;
                        currentState = State.STACK_TO_BACKDROP_SIDE;
                        break;
                    case PARK:
                        currentState = State.IDLE;
                        break;
                    case IDLE:
                        break;
                }
                drive.update();
                if (!isPathPlanning) {
                    updateSlides();
                    updatehSlides();
                }
            }
        } catch (Exception e) {
            RobotLog.vv("Exception:", e.getMessage());
        } finally {
            if(!isPathPlanning) {
                robot.close();
            }
        }
    }

    private void updateSlides() {
        //reset slide encoder if switch touched
        if (!robot.slideSwitch.isTouch()) robot.slides.resetPosition();
        if (!robot.slides.isBusy()) robot.slides.setPower(0f);

        if (target == CenterStageConstants.INIT && robot.slideSwitch.isTouch()) {
            robot.slides.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            robot.slides.setPower(-1f);
        } else if (target == CenterStageConstants.INIT && !robot.slideSwitch.isTouch()) {
            robot.slides.setPower(0f);
        }

        if (target != CenterStageConstants.INIT) {
            //move slides to position
            robot.slides.setTargetPosition(target);
            robot.slides.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
            robot.slides.setPower(1f);
        }
    }

    private void updatehSlides(){
        if(!robot.hslides.isBusy()) robot.hslides.setPower(0f);
        if (!robot.hSwitch.isTouch()) robot.hslides.resetPosition();

        if(targeth == CenterStageConstants.INIT && robot.hSwitch.isTouch()){
            robot.hslides.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            robot.hslides.setPower(-1f);
        } else if (targeth == CenterStageConstants.INIT && !robot.hSwitch.isTouch()){
            robot.hslides.setPower(0f);
        }

        if (targeth != CenterStageConstants.INIT) {
            //move slides to position
            robot.hslides.setTargetPosition(targeth);
            robot.hslides.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
            robot.hslides.setPower(1f);
        }

    }
}
