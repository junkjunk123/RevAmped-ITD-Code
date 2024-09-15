package org.firstinspires.ftc.teamcode.RevAmped2022.Autonomous.Centerstage;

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
import org.firstinspires.ftc.teamcode.RevAmped2022.Utils.sensors.HSVData;
import org.firstinspires.ftc.teamcode.RevAmped2022.Utils.sensors.PipelineRedStackSide;
import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;
import org.firstinspires.ftc.teamcode.roadrunner.trajectorysequence.TrajectorySequence;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;

import revAmped.components.CenterStageRobot.Mechanisms.AutoRedRobotRevAmpedCS;
import revAmped.config.CenterStageConstants;

@Autonomous(group = "drive")
@Disabled
public class RedCSStacksideDoubleCycleAuto extends LinearOpMode{
    private AutoRedRobotRevAmpedCS robot;
    private OpenCvCamera webcam;
    private PipelineRedStackSide redSide;

    public int target = 0;
    public int targeth = 0;
    boolean isPathPlanning = false;
    String pos;
    long depowait = 0;
    boolean depowaiton = false;
    String depoTurnPos;
    int cycle = 0;
    boolean switchdrop = false;
    boolean switchget = false;
    long firstDetect = Integer.MAX_VALUE;
    boolean isFirstTime = false;
    boolean collectpixel = false;
    TrajectorySequence Park_To_Mark_MID;
    TrajectorySequence Mark_To_Stack_MID;
    TrajectorySequence Stack_To_Drop0_MID;
    TrajectorySequence Drop_To_Stack1_MID;
    TrajectorySequence Stack_To_Drop1_MID;
    TrajectorySequence Drop_To_Stack2_MID;
    TrajectorySequence Stack_To_Drop2_MID;
    private enum State {
        Park_To_Mark,
        Mark_To_Stack,
        Drop_To_Stack,
        Stack_To_Drop,
    }

    State currentState = State.Park_To_Mark;
    @Override
    public void runOpMode() throws InterruptedException {
        try {
            if (!isPathPlanning) {
                robot = new AutoRedRobotRevAmpedCS(this);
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

            try {
                redSide = new PipelineRedStackSide();
                webcam.setPipeline(redSide);

                Pose2d startPose = new Pose2d(-39, -65, Math.toRadians(270));
                drive.setPoseEstimate(startPose);

                Park_To_Mark_MID = drive.trajectorySequenceBuilder(startPose).setReversed(true)
                        .lineToLinearHeading(new Pose2d(-37, -38, Math.toRadians(180)))
                        .build();

                Mark_To_Stack_MID = drive.trajectorySequenceBuilder(Park_To_Mark_MID.end())
                        .lineToConstantHeading(new Vector2d(-57, -39))
                        .addTemporalMarker(1, 0.0, () -> {
                            if(!isPathPlanning) {
                                //  will run 90% of the way through the path, plus 0 seconds
                                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_TOP);
                                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_TOP);
                                robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
                            }
                        })
                        .build();

                Stack_To_Drop0_MID = drive.trajectorySequenceBuilder(Mark_To_Stack_MID.end())
                        .strafeLeft(107)
                        .addTemporalMarker(0,0.0, () -> {
                            if (!isPathPlanning) {
                                targeth = -200;
                            }
                        })
                        .addTemporalMarker(0.1, 0.0,() -> {
                            if(!isPathPlanning) {
                                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_MIDDLE);
                                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                            }
                        })
                        .addTemporalMarker(0.15, 0.0,() -> {
                            if(!isPathPlanning) {
                                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                            }
                        })
                        .addTemporalMarker(0.2, 0.0,() -> {
                            if(!isPathPlanning) {
                                robot.intake.setPower(-0.1f);
                            }
                        })
                        .addTemporalMarker(0.3, 0.0,() -> {
                            if(!isPathPlanning) {
                                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DEPO);
                                robot.intake.setPower(1f);
                            }
                        })
                        .addTemporalMarker(0.32, 0.0,() -> {
                            if(!isPathPlanning) {
                                robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_OPEN);
                            }
                        })
                        .addTemporalMarker(0.4, 0.0,() -> {
                            if(!isPathPlanning) {
                                robot.intake.setPower(0f);
                                robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_CLOSE);
                                robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_CLOSE);
                            }
                        })
                        .addTemporalMarker(1, 0.0, () -> {
                            if(!isPathPlanning) {
                                robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
                                robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                                collectpixel = true;
                            }
                        })
                        .addSpatialMarker(new Vector2d(20,-39), () -> {
                            depowaiton = true;
                            target = CenterStageConstants.AUTO_SLIDES + 100;
                            depowait = System.currentTimeMillis();
                            depoTurnPos = "LEFT_EXTREME";
                        })
                        .build();

                Drop_To_Stack1_MID = drive.trajectorySequenceBuilder(Stack_To_Drop0_MID.end())
                        .strafeRight(82)
                        .addTemporalMarker(0.1, () -> {
                            if(!isPathPlanning) {
                                robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                                robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
                                robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                            }
                        })
                        .addTemporalMarker(0.3, () -> {
                            target = CenterStageConstants.INIT;
                            targeth = CenterStageConstants.AUTO_HSLIDES_OUT;
                        }).addTemporalMarker(0.99, 0.0, () -> {
                            if(!isPathPlanning) {
                                //  will run 90% of the way through the path, plus 0 seconds
                                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_3AND4);
                                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_3AND4);
                                robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
                            }
                        })
                        .build();

                Stack_To_Drop1_MID = drive.trajectorySequenceBuilder(Drop_To_Stack1_MID.end())
                        .strafeLeft(82)
                        .addTemporalMarker(0,0.0, () -> {
                            if (!isPathPlanning) {
                                targeth = -200;
                            }
                        })
                        .addTemporalMarker(0.1, 0.0,() -> {
                            if(!isPathPlanning) {
                                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_MIDDLE);
                                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                            }
                        })
                        .addTemporalMarker(0.15, 0.0,() -> {
                            if(!isPathPlanning) {
                                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                            }
                        })
                        .addTemporalMarker(0.2, 0.0,() -> {
                            if(!isPathPlanning) {
                                robot.intake.setPower(-0.1f);
                            }
                        })
                        .addTemporalMarker(0.3, 0.0,() -> {
                            if(!isPathPlanning) {
                                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DEPO);
                                robot.intake.setPower(1f);
                            }
                        })
                        .addTemporalMarker(0.32, 0.0,() -> {
                            if(!isPathPlanning) {
                                robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_OPEN);
                            }
                        })
                        .addTemporalMarker(0.4, 0.0,() -> {
                            if(!isPathPlanning) {
                                robot.intake.setPower(0f);
                                robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_CLOSE);
                                robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_CLOSE);
                            }
                        })
                        .addTemporalMarker(1, 0.0, () -> {
                            if(!isPathPlanning) {
                                robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
                                robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                                collectpixel = true;
                            }
                        })
                        .addSpatialMarker(new Vector2d(20,-39), () -> {
                            depowaiton = true;
                            target = CenterStageConstants.AUTO_SLIDES + 300;
                            depowait = System.currentTimeMillis();
                            depoTurnPos = "MIDDLE";
                        })
                        .build();

                Drop_To_Stack2_MID = drive.trajectorySequenceBuilder(Stack_To_Drop1_MID.end())
                        .strafeRight(82)
                        .addTemporalMarker(0.1, () -> {
                            if(!isPathPlanning) {
                                robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                                robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
                                robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                            }
                        })
                        .addTemporalMarker(0.3, () -> {
                            target = CenterStageConstants.INIT;
                            targeth = CenterStageConstants.AUTO_HSLIDES_OUT;
                        }).addTemporalMarker(0.99, 0.0, () -> {
                            if(!isPathPlanning) {
                                //  will run 90% of the way through the path, plus 0 seconds
                                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_2STACK);
                                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_2STACK);
                                robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
                            }
                        })
                        .build();

                Stack_To_Drop2_MID = drive.trajectorySequenceBuilder(Drop_To_Stack2_MID.end())
                        .strafeLeft(82)
                        .addTemporalMarker(0,0.0, () -> {
                            if (!isPathPlanning) {
                                targeth = -200;
                            }
                        })
                        .addTemporalMarker(0.1, 0.0,() -> {
                            if(!isPathPlanning) {
                                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_MIDDLE);
                                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                            }
                        })
                        .addTemporalMarker(0.15, 0.0,() -> {
                            if(!isPathPlanning) {
                                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                            }
                        })
                        .addTemporalMarker(0.2, 0.0,() -> {
                            if(!isPathPlanning) {
                                robot.intake.setPower(-0.1f);
                            }
                        })
                        .addTemporalMarker(0.3, 0.0,() -> {
                            if(!isPathPlanning) {
                                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DEPO);
                                robot.intake.setPower(1f);
                            }
                        })
                        .addTemporalMarker(0.32, 0.0,() -> {
                            if(!isPathPlanning) {
                                robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_OPEN);
                            }
                        })
                        .addTemporalMarker(0.4, 0.0,() -> {
                            if(!isPathPlanning) {
                                robot.intake.setPower(0f);
                                robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_CLOSE);
                                robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_CLOSE);
                            }
                        })
                        .addTemporalMarker(1, 0.0, () -> {
                            if(!isPathPlanning) {
                                robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
                                robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                                collectpixel = true;
                            }
                        })
                        .addSpatialMarker(new Vector2d(20,-39), () -> {
                            depowaiton = true;
                            target = CenterStageConstants.AUTO_SLIDES + 300;
                            depowait = System.currentTimeMillis();
                            depoTurnPos = "MIDDLE";
                        })
                        .build();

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

            while (opModeInInit()) {
                telemetry.addData("hsv1", HSVData.getHsv1());
                telemetry.addData("hsv2", HSVData.getHsv2());
                telemetry.addData("hsv3", HSVData.getHsv3());
//                telemetry.addData("POSITION", HSVData.POSITION);
                telemetry.update();
            }

            waitForStart();

            if (isPathPlanning) {
                pos = "LEFT"; //force to setup team element position when path planning.
            } else {
                if (redSide.position == PipelineRedStackSide.Position.LEFT) pos = "LEFT";
                else if (redSide.position == PipelineRedStackSide.Position.MIDDLE) pos = "MID";
                else if (redSide.position == PipelineRedStackSide.Position.RIGHT) pos = "RIGHT";
            }

            while (opModeIsActive() && !isStopRequested()) {
                switch (currentState) {
                    case Park_To_Mark:
                        if (pos == "MID") {
                            drive.followTrajectorySequenceAsync(Park_To_Mark_MID);
                        }

                        else if(!isPathPlanning && robot.purplePixelDropper.getPosition() > (CenterStageConstants.PURPLERIGHTOUT + (15/255f))){
                            int temp = (int) (waitTimer1.milliseconds() / 35);
                            if(pos == "RIGHT") temp = (int) (waitTimer1.milliseconds() / 65);
                            robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLERIGHTIN - ((1 * temp) / 255f));
                        }

                        if ((isPathPlanning && waitTimer1.milliseconds() >= 2000) || !drive.isBusy() ) {
                            if (!isPathPlanning){
                                robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLERIGHTOUT);
                            }
                            if (pos == "MID") {
                                drive.followTrajectorySequenceAsync(Mark_To_Stack_MID);
                            }
                            currentState = State.Mark_To_Stack;
                            waitTimer1.reset();
                        }
                        break;

                    case Mark_To_Stack:
                        if (pos == "MID") {
                            drive.followTrajectorySequenceAsync(Mark_To_Stack_MID);
                        }

                        if ((isPathPlanning && waitTimer1.milliseconds() >= 2500) || (!isPathPlanning && (robot.intakeSensor.getVoltage() < 2.0 || waitTimer1.milliseconds() > 5000))) {
                            waitTimer1.reset();
                            drive.followTrajectorySequenceAsync(Stack_To_Drop0_MID);
                            currentState = State.Stack_To_Drop;
                            switchdrop = true;
                        }
                        break;

                    case Stack_To_Drop:
                        if (pos == "MID" && cycle == 0 && switchdrop == true) {
                            drive.followTrajectorySequenceAsync(Stack_To_Drop0_MID);
                            switchdrop = false;
                            cycle++;
                        } else if (pos == "MID" && cycle == 1 && switchdrop == true) {
                            drive.followTrajectorySequenceAsync(Stack_To_Drop1_MID);
                            switchdrop = false;
                            cycle++;
                        } else if (pos == "MID" && cycle == 2 && switchdrop == true) {
                            drive.followTrajectorySequenceAsync(Stack_To_Drop2_MID);
                            switchdrop = false;
                            cycle++;
                        }

                        if (collectpixel) {
                            collectpixel = false;
                            switchdrop = true;
                            waitTimer1.reset();
                            isFirstTime = false;
                            firstDetect = Integer.MAX_VALUE;
                            currentState = State.Drop_To_Stack;
                        }
                        break;

                    case Drop_To_Stack:
                        updateSensor();
                        if (pos == "MID" && cycle == 1 && switchget == true) {
                            drive.followTrajectorySequenceAsync(Drop_To_Stack1_MID);
                            switchget = false;
                        } else if (pos == "MID" && cycle == 2 && switchget == true) {
                            drive.followTrajectorySequenceAsync(Drop_To_Stack2_MID);
                            switchget = false;
                        }

                        if (isPathPlanning || ((robot.intakeSensor.getVoltage() < 1.0 && isFirstTime && (System.currentTimeMillis() - firstDetect > 200) || waitTimer1.milliseconds() >= 1250) && !drive.isBusy())) {
                            waitTimer1.reset();
                            currentState = State.Stack_To_Drop;
                            switchdrop = true;
                        }
                        break;
                }

                if(!isPathPlanning) {
                    drive.update();
                    updateSlides();
                    updatehSlides();

                    robot.droneLauncher.setPosition(CenterStageConstants.DRONE_REST); //little airplane must be enslaved forever hahaha

                    if (depowaiton == true && System.currentTimeMillis() - depowait > 300) {
                        if (depoTurnPos == "MIDDLE") {
                            robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO);
                            robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_MIDDLE);
                        }

                        if (depoTurnPos == "LEFT_EXTREME") {
                            robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
                            robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_LEFT_EXTREME);
                        }

                        if (depoTurnPos == "RIGHT_EXTREME") {
                            robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
                            robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_RIGHT_EXTREME);
                        }

                        depowaiton = false;
                    }
                }
            }

            if (isStopRequested()) return;

        } catch (Exception e) {
            RobotLog.vv("Exception:", e.getMessage());
        } finally {
            robot.close();
        }
    }
    private void updateSensor(){
        if(!isPathPlanning) {
            if (robot.intakeSensor.getVoltage() < 1.0 && !isFirstTime) {
                firstDetect = System.currentTimeMillis();
                isFirstTime = true;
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
        } else if (targeth <= CenterStageConstants.INIT && !robot.hSwitch.isTouch()){
            robot.hslides.setPower(0f);
            targeth = CenterStageConstants.INIT;
        }

        if (targeth != CenterStageConstants.INIT) {
            //move slides to position
            robot.hslides.setTargetPosition(targeth);
            robot.hslides.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
            robot.hslides.setPower(1f);
        }

    }
}