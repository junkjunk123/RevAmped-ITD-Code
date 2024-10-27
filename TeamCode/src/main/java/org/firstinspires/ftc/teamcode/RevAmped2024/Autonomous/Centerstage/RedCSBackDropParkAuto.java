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
import org.firstinspires.ftc.teamcode.RevAmped2024.Utils.sensors.PipelineBlueSide;
import org.firstinspires.ftc.teamcode.RevAmped2024.Utils.sensors.PipelineRedSide;
import org.firstinspires.ftc.teamcode.roadrunner.drive.DriveConstants;
import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;
import org.firstinspires.ftc.teamcode.roadrunner.trajectorysequence.TrajectorySequence;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;

import revAmped.components.CenterStageRobot.Mechanisms.AutoRedRobotRevAmpedCS;
import revAmped.config.CenterStageConstants;
import revAmped.linear.util.SelectLinear;

@Autonomous(group = "drive")
@Disabled
public class RedCSBackDropParkAuto extends LinearOpMode {
    private AutoRedRobotRevAmpedCS robot;
    private OpenCvCamera webcam;

    private PipelineRedSide redSide;
    private PipelineBlueSide blueSide;

    public int target = 0;
    public int targeth = 0;

    private enum Door{
        CLOSE,
        OPEN,
    }

    TrajectorySequence park_to_mark_drop_mid;
    TrajectorySequence park_to_mark_drop_left;
    TrajectorySequence park_to_mark_drop_right;
    TrajectorySequence go_get_cycle_mid;
    TrajectorySequence go_get_cycle_left;
    TrajectorySequence go_get_cycle_right;

    TrajectorySequence go_to_backdrop_side;
    TrajectorySequence drop_first_cycle;

    TrajectorySequence go_to_park_far;
    TrajectorySequence go_to_park_near;
    TrajectorySequence go_to_park_mid;
    TrajectorySequence drop_to_stack;
    TrajectorySequence stack_to_backdrop_side_1;
    private enum State{
        PARK_TO_MARK,
        MARK_TO_BACKDROP,
        PARK,
        IDLE,
        WAIT0,
        DROP_CYCLE_ONTO_BACKDROP,
        WAIT3,
        DROP_FIRST_CYCLE,
        DROP_PRELOAD_PIXEL_ONTO_BACKDROP,
        GO_GET_CYCLE,
        GO_TO_BACKDROP_SIDE,
    }

    State currentState = State.IDLE;
    Door doorStatus = Door.OPEN;
    boolean isPathPlanning = false;
    String pos = "MID";

    @Override
    public void runOpMode() throws InterruptedException {
        try {
            if(!isPathPlanning) {
                robot = new AutoRedRobotRevAmpedCS(this);
            }else {
                robot = null;
            }
            SampleMecanumDrive drive = new SampleMecanumDrive(hardwareMap);
//            // Camera Init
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

            //setup default value for pathplaning
            boolean isRed = false;
            double waitToStartSec = 0;
            double waitToDrop = 2;
            String parking = "Near";
            boolean skipCycle = true;
            boolean isParkNear = true, isParkFar = true, isParkMid = true;
            if(!isPathPlanning) {
                SelectLinear sl = new SelectLinear(this);
                isRed = sl.selectAlliance();
                waitToStartSec = sl.waitToStartTimerFunction();
                waitToDrop = sl.waitToDropTimerFunction();
                parking = sl.selectParking();
                skipCycle = sl.selectSkipCycle();
            }
            isParkNear = parking.equalsIgnoreCase("Near") ? true : false;
            isParkFar = parking.equalsIgnoreCase("Far") ? true : false;
            isParkMid = parking.equalsIgnoreCase("Middle") ? true : false;
            telemetry.addData("Red Alliance?", isRed);
            telemetry.addData("Wait to start in Seconds: ", waitToStartSec);
            telemetry.addData("Wait to drop in Seconds ", waitToDrop);
            telemetry.addData("Skip Cycle? ", skipCycle);
            telemetry.addData("Park ", parking);
            telemetry.addData("Mode", "waiting for start");
            telemetry.update();

            try {
                if (isRed) {
                    redSide = new PipelineRedSide();
                    webcam.setPipeline(redSide);

                    Pose2d startPose = new Pose2d(15, -65, Math.toRadians(270));
                    drive.setPoseEstimate(startPose);
                    //red
                    park_to_mark_drop_mid = drive.trajectorySequenceBuilder(startPose).setReversed(true)
                            .lineToLinearHeading(new Pose2d(19, -37, Math.toRadians(180))) //avoid moving team element
                            .addDisplacementMarker( () -> {
                                if(!isPathPlanning) {
                                    robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLERIGHTOUT);
                                }
                            })
                            .waitSeconds(0.5) // drop pixel
                            .lineToLinearHeading(new Pose2d(52.65, -41.5, Math.toRadians(180)))
                            .addTemporalMarker(0.6, () -> {
                                target = CenterStageConstants.AUTO_SLIDES+25;
                            })
                            .addTemporalMarker(1.2, () -> {
                                if (!isPathPlanning) {
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_LEFT_EXTREME);
                                }
                            })
                            .build();
                    //red
                    park_to_mark_drop_right = drive.trajectorySequenceBuilder(startPose).setReversed(true)
                            .lineToLinearHeading(new Pose2d(26, -48.25, Math.toRadians(180)))
                            .addDisplacementMarker( () -> {
                                if(!isPathPlanning) {
                                    robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLERIGHTOUT);
                                }
                            })
                            .waitSeconds(0.5)
                            .lineToLinearHeading(new Pose2d(51.25, -47.75, Math.toRadians(180)))
                            .addTemporalMarker(0.6, () -> {
                                target = CenterStageConstants.AUTO_SLIDES + 50;
                            })
                            .addTemporalMarker(1.2, () -> {
                                if (!isPathPlanning) {
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_LEFT_EXTREME);
                                }
                            })
                            .build();
                    //red
                    park_to_mark_drop_left = drive.trajectorySequenceBuilder(startPose).setReversed(true)
                            .splineToConstantHeading(new Vector2d(11.5,-33), Math.toRadians(90))
                            .addDisplacementMarker( () -> {
                                if(!isPathPlanning) {
                                    robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLERIGHTOUT);
                                }
                            })
                            .waitSeconds(0.25)
                            .lineToSplineHeading(new Pose2d(52.75, -32, Math.toRadians(180)))
                            .addTemporalMarker(0.6, () -> {
                                target = CenterStageConstants.AUTO_SLIDES-50;
                            })
                            .addTemporalMarker(1.2, () -> {
                                if (!isPathPlanning) {
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_RIGHT_EXTREME);
                                }
                            })
                            .build();
                    //red
                    drop_to_stack = drive.trajectorySequenceBuilder(park_to_mark_drop_mid.end())
                            .lineToConstantHeading(new Vector2d(18, -62.5))
                            .lineToConstantHeading(new Vector2d(-37, -62.5),
                                    SampleMecanumDrive.getVelocityConstraint(0.8 * DriveConstants.MAX_VEL, Math.toRadians(70), DriveConstants.TRACK_WIDTH),
                                    SampleMecanumDrive.getAccelerationConstraint(35))
                            .lineToConstantHeading(new Vector2d(-54.5, -36.5))
                            .addTemporalMarker(0.0, () -> {
                                if(!isPathPlanning) {
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                                }
                            })
                            .addTemporalMarker(0.2,0, () -> {
                                if(!isPathPlanning) {
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                                }
                            })
                            .addTemporalMarker(0.25,0, () -> {
                                if(!isPathPlanning) {
                                    target = CenterStageConstants.INIT;
                                }
                            })
                            .addTemporalMarker(1, 0.0, () -> {
                                if(!isPathPlanning) {
                                    //  will run 90% of the way through the path, plus 0 seconds
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_5STACK);
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_5STACK);
                                    robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
                                }
                            })
                            .build();

                    //red
                    stack_to_backdrop_side_1 = drive.trajectorySequenceBuilder(drop_to_stack.end())
                            .waitSeconds(0.25)
                            .lineToConstantHeading(new Vector2d(-37, -63))
                            .lineToConstantHeading(new Vector2d(18, -63),
                                    SampleMecanumDrive.getVelocityConstraint(0.8 * DriveConstants.MAX_VEL, Math.toRadians(70), DriveConstants.TRACK_WIDTH),
                                    SampleMecanumDrive.getAccelerationConstraint(35))
                            .lineToConstantHeading(new Vector2d(49, -44))
                            .addTemporalMarker(0.1, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                                }
                            })
                            .addTemporalMarker(0.5, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DEPO);
                                    robot.intake.setPower(-0.1f);
                                }
                            })
                            .addTemporalMarker(0.65, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intake.setPower(1f);
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_OPEN);
                                }
                            })
                            .addTemporalMarker(0.75, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intake.setPower(0f);
                                    robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_CLOSE);
                                    robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_CLOSE);
                                }
                            })
                            .addTemporalMarker(0.8, 0.0, () -> {
                                if(!isPathPlanning) {
                                    target = CenterStageConstants.AUTO_SLIDES + 250;
                                }
                            })
                            .addTemporalMarker(0.9, 0.0, () -> {
                                if(!isPathPlanning) {
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_MIDDLE);
                                }
                            })
                            .addTemporalMarker(1, 0.0, () -> {
                                if(!isPathPlanning) {
                                    robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                                    robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
                                }
                            })
                            .waitSeconds(0.25)
                            .build();
                    //red
                    go_to_park_near = drive.trajectorySequenceBuilder(stack_to_backdrop_side_1.end())
                            .lineToSplineHeading(new Pose2d(49, -63, Math.toRadians(180)))
                            .addTemporalMarker(0.3, () -> {
                                if(!isPathPlanning) {
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
                                }
                            })
                            .addTemporalMarker(0.5, () -> {
                                target = CenterStageConstants.INIT;
                            })
                            .build();
                    //red
                    go_to_park_mid = drive.trajectorySequenceBuilder(stack_to_backdrop_side_1.end())
                            .lineToConstantHeading(new Vector2d(47, -38))
                            .addTemporalMarker(0,0, () -> {
                                if(!isPathPlanning) {
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
                                }
                            })
                            .addTemporalMarker(0.5, () -> {
                                target = CenterStageConstants.INIT;
                            })
                            .build();

                    //red
                    go_to_park_far = drive.trajectorySequenceBuilder(stack_to_backdrop_side_1.end())
                            .lineToSplineHeading(new Pose2d(52, -12, Math.toRadians(180)))
                            .addTemporalMarker(0.3, () -> {
                                if(!isPathPlanning) {
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
                                }
                            })
                            .addTemporalMarker(0.5, () -> {
                                target = CenterStageConstants.INIT;
                            })
                            .build();

                } else {
                    blueSide = new PipelineBlueSide();
                    webcam.setPipeline(blueSide);

                    Pose2d startPose = new Pose2d(15, 65, Math.toRadians(90));
                    drive.setPoseEstimate(startPose);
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
            if(!isPathPlanning) {
                robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                robot.hslides.resetPosition();
            }
            waitForStart();
            if(!isPathPlanning) {
                robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_CLOSE);
                robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_CLOSE);
            }

            if(isPathPlanning) {
                pos = "RIGHT"; //force to setup team element position when path planning.
            }else {
                if (isRed) {
                    if (redSide.position == PipelineRedSide.Position.LEFT) pos = "LEFT";
                    else if (redSide.position == PipelineRedSide.Position.MIDDLE) pos = "MID";
                    else if (redSide.position == PipelineRedSide.Position.RIGHT) pos = "RIGHT";
                } else {
                    if (blueSide.position == PipelineBlueSide.Position.LEFT) pos = "LEFT";
                    else if (blueSide.position == PipelineBlueSide.Position.MIDDLE) pos = "MID";
                    else if (blueSide.position == PipelineBlueSide.Position.RIGHT) pos = "RIGHT";
                }
            }
            if (isStopRequested()) return;


            waitTimer1.reset();
            currentState = State.WAIT0;

            while (opModeIsActive() && !isStopRequested()) {
                switch (currentState) {
                    case WAIT0:
                        if (waitTimer1.seconds() >= waitToStartSec || (isPathPlanning && waitTimer1.milliseconds()>1000)){
                            if(pos == "MID") {
                                drive.followTrajectorySequenceAsync(park_to_mark_drop_mid);
                            }else if (pos == "RIGHT") {
                                drive.followTrajectorySequenceAsync(park_to_mark_drop_right);
                            } else if (pos == "LEFT") {
                                drive.followTrajectorySequenceAsync(park_to_mark_drop_left);
                            }
                            waitTimer1.reset();
                            currentState = State.PARK_TO_MARK;
                        }
                        break;
                    case PARK_TO_MARK:
                        //slowly push out purple pixel here
                        if (!isPathPlanning && !isRed && robot.purplePixelDropper.getPosition() < (CenterStageConstants.PURPLERIGHTOUT - (10/255f))) {
                            int temp = (int) (waitTimer1.milliseconds() / 35);
                            robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLERIGHTIN + ((1 * temp) / 255f));
                        }
                        else if(!isPathPlanning && isRed && robot.purplePixelDropper.getPosition() > (CenterStageConstants.PURPLERIGHTOUT + (5/255f))){
                            int temp = (int) (waitTimer1.milliseconds() / 35);
                            robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLERIGHTIN - ((1 * temp) / 255f));
                        }
                        if ((isPathPlanning && waitTimer1.milliseconds()>8000) || !drive.isBusy()) {
                            waitTimer1.reset();
                            currentState = State.MARK_TO_BACKDROP;
                        }
                        break;
                    case MARK_TO_BACKDROP:
                        if (isPathPlanning || !drive.isBusy()){
                            waitTimer1.reset();
                            currentState = State.DROP_PRELOAD_PIXEL_ONTO_BACKDROP;
                        }
                        break;
                    case DROP_PRELOAD_PIXEL_ONTO_BACKDROP:
                        if(!isPathPlanning) {
                            robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                            robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
                        }
                        if(!isPathPlanning && waitTimer1.milliseconds() >= 400 && waitTimer1.milliseconds() < 1000){
                            target = CenterStageConstants.AUTO_SLIDES + 500;
                            robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                        }
                        if (isPathPlanning || waitTimer1.milliseconds() >= 1000) {
                            if (!isPathPlanning) {
                                robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
                            }
                            waitTimer1.reset();
                            if (skipCycle) {
                                if (isParkNear) {
                                    drive.followTrajectorySequenceAsync(go_to_park_near);
                                } else if (isParkFar) {
                                    drive.followTrajectorySequenceAsync(go_to_park_far);
                                } else {
                                    drive.followTrajectorySequenceAsync(go_to_park_mid);
                                }
                                waitTimer1.reset();
                                currentState = State.PARK;
                            } else {
                                drive.followTrajectorySequenceAsync(drop_to_stack);
                                waitTimer1.reset();
                                currentState = State.GO_GET_CYCLE;
                            }
                        }
                        break;
                    case GO_GET_CYCLE:
                        skipCycle = false;
                        if ((isPathPlanning && waitTimer1.milliseconds()>3000) || !drive.isBusy()) {
                            waitTimer1.reset();
                            drive.followTrajectorySequenceAsync(stack_to_backdrop_side_1);
                            currentState = State.GO_TO_BACKDROP_SIDE;
                        }
                        break;
                    case GO_TO_BACKDROP_SIDE:
                        if (!drive.isBusy() || (isPathPlanning && waitTimer1.milliseconds()>3000)) {
                            waitTimer1.reset();
                            currentState = State.DROP_FIRST_CYCLE;
                        }
                        break;
                    case DROP_FIRST_CYCLE:
                        if ((isPathPlanning && waitTimer1.milliseconds() > 3000) || waitTimer1.seconds() >= waitToDrop) {
                            waitTimer1.reset();
                            drive.followTrajectorySequenceAsync(drop_first_cycle);
                            currentState = State.DROP_CYCLE_ONTO_BACKDROP;
                        }
                        break;
                    case DROP_CYCLE_ONTO_BACKDROP:
                        if(!isPathPlanning && !drive.isBusy()){
                            waitTimer1.reset();
                            currentState = State.WAIT3;
                        }
                        break;
                    case WAIT3:
                        if ((isPathPlanning && waitTimer1.milliseconds() > 3000) || waitTimer1.milliseconds() >= 1000){
                            if (isParkNear) {
                                drive.followTrajectorySequenceAsync(go_to_park_near);
                            }else if (isParkFar) {
                                drive.followTrajectorySequenceAsync(go_to_park_far);
                            }else {
                                drive.followTrajectorySequenceAsync(go_to_park_mid);
                            }
                            currentState = State.PARK;
                            waitTimer1.reset();
                        }
                        break;
                    case PARK:
                        if ((isPathPlanning && waitTimer1.milliseconds()>3000) || !drive.isBusy()) {
                            currentState = State.IDLE;
                        }
                        break;
                    case IDLE:
                        break;
                }
                drive.update();
                if(!isPathPlanning) {
                    updateSlides();
                    updatehSlides();
                }
            }
        } catch (Exception e) {
            RobotLog.vv("Exception:", e.getMessage());
        } finally {
            robot.close();
        }
    }

    private void updateSlides() {
        //reset slide encoder if switch touched
        if (!robot.slideSwitch.isTouch()) robot.slides.resetPosition();
        if(!robot.slides.isBusy()) robot.slides.setPower(0f);

        if(target == CenterStageConstants.INIT && robot.slideSwitch.isTouch()){
            robot.slides.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            robot.slides.setPower(-1f);
        } else if (target == CenterStageConstants.INIT && !robot.slideSwitch.isTouch()){
            robot.slides.setPower(0f);
        }

        if (target != CenterStageConstants.INIT) {
            //move slides to position
            robot.slides.setTargetPosition(target);
            robot.slides.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
            robot.slides.setPower(1f);
        }
    }

    private void dropPixelOntoBackDrop(ElapsedTime waitTimer1) {
        if(waitTimer1.milliseconds() < 1000) {
            if (!isPathPlanning) {
                robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO);
                robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_MIDDLE);
            }
        }
        if(waitTimer1.milliseconds() >= 1000 && waitTimer1.milliseconds() < 1500){
            if(!isPathPlanning) {
                robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
            }
        }
        if (waitTimer1.milliseconds() >= 1500 && waitTimer1.milliseconds() < 2000) {
            target = CenterStageConstants.AUTO_SLIDES + 500;
            if(!isPathPlanning) {
                robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
            }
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
