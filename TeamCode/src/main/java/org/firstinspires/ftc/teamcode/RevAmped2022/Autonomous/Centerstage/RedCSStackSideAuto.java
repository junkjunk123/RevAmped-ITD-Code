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
import org.firstinspires.ftc.teamcode.RevAmped2022.Utils.sensors.PipelineRedStackSide;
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
public class RedCSStackSideAuto extends LinearOpMode {
    private AutoRedRobotRevAmpedCS robot;
    private OpenCvCamera webcam;
    private PipelineRedStackSide redSide;

    public int target = 0;
    public int targeth = 0;

    private enum Door {
        CLOSE,
        OPEN,
    }

    TrajectorySequence park_to_mark_mid;
    TrajectorySequence park_to_mark_left;
    TrajectorySequence park_to_mark_right;

    TrajectorySequence left_mark_to_stack;
    TrajectorySequence mid_mark_to_stack;
    TrajectorySequence right_mark_to_stack;
    TrajectorySequence stack_to_backdrop_side;
    TrajectorySequence stack_to_backdrop_side_1;
    TrajectorySequence backdrop_side_to_drop_mid;
    TrajectorySequence backdrop_side_to_drop_left;
    TrajectorySequence backdrop_side_to_drop_right;
    TrajectorySequence drop_to_park_near;
    TrajectorySequence drop_to_park_far;
    TrajectorySequence drop_to_park_mid;
    TrajectorySequence drop_to_stack;
    TrajectorySequence drop_to_stack_mid;
    TrajectorySequence drop_to_stack_right;
    TrajectorySequence drop_to_stack_left;

    private enum State {
        PARK_TO_MARK,
        //MARK_TO_PARK,
        MARK_TO_STACK,
        STACK_TO_BACKDROP_SIDE,
        PARK_TO_BACKDROP,
        BACKDROP_TO_PARK,
        PARK,
        IDLE,
        WAIT0,
        WAIT1,
        WAIT3,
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
    boolean bruhwhyamihere = false;
    long timestampbruhwhyamihere = 0;
    String depoTurnPos = "LEFT_EXTREME";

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

            //setup default value for pathplaning
            boolean isRed ;
            double waitToBackDropSec = 0.0;
            String parking = "Near";
            boolean isParkNear = true, isParkFar = true, isParkMid = true;
            boolean skipCycle = false;
            if(isPathPlanning){
                isRed = false;
                waitToBackDropSec = 0.0;
            } else {
                SelectLinear sl = new SelectLinear(this);
                isRed = sl.selectAlliance();
                waitToBackDropSec = sl.waitToParkTimerFunction();
                parking = sl.selectParking();
                skipCycle = sl.selectSkipCycle();
            }
            isParkNear = parking.equalsIgnoreCase("Near") ? true : false;
            isParkFar = parking.equalsIgnoreCase("Far") ? true : false;
            isParkMid = parking.equalsIgnoreCase("Middle") ? true : false;
            telemetry.addData("Red Alliance?", isRed);
            telemetry.addData("Wait to go to BackDrop (second): ", waitToBackDropSec);
            telemetry.addData("Park ", parking);
            telemetry.addData("Skip Cycle ?", skipCycle);
            telemetry.addData("Mode", "waiting for start");
            telemetry.update();

            try {
                if (isRed) {
                    redSide = new PipelineRedStackSide();
                    webcam.setPipeline(redSide);

                    Pose2d startPose = new Pose2d(-39, -65, Math.toRadians(270));
                    drive.setPoseEstimate(startPose);

                    //red
                    park_to_mark_right = drive.trajectorySequenceBuilder(startPose).setReversed(true)
                            .lineToLinearHeading(new Pose2d(-37, -38, Math.toRadians(180)))
                            .lineToConstantHeading(new Vector2d(-20, -41))
                            .build();
                    //red
                    park_to_mark_mid = drive.trajectorySequenceBuilder(startPose).setReversed(true)
                            .lineToLinearHeading(new Pose2d(-37, -38, Math.toRadians(180)))
                            .build();
                    //red
                    park_to_mark_left = drive.trajectorySequenceBuilder(startPose).setReversed(true)
                            .lineToLinearHeading(new Pose2d(-44, -39, Math.toRadians(180)))
                            .build();

                    //red
                    right_mark_to_stack = drive.trajectorySequenceBuilder(park_to_mark_right.end())
                            .lineToConstantHeading(new Vector2d(-56, -39))
                            .addDisplacementMarker( () -> {
                                if(!isPathPlanning) {
                                    //  will run 90% of the way through the path, plus 0 seconds
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_TOP);
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_TOP);
                                    robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
                                }
                            })
                            .lineToConstantHeading(new Vector2d(-57, -39))
                            .build();
                    //red
                    mid_mark_to_stack = drive.trajectorySequenceBuilder(park_to_mark_mid.end())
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
                    //red
                    left_mark_to_stack = drive.trajectorySequenceBuilder(park_to_mark_left.end())
                            .lineToConstantHeading(new Vector2d(-57.25, -39))
                            .addTemporalMarker(1, 0.0, () -> {
                                if(!isPathPlanning) {
                                    //  will run 90% of the way through the path, plus 0 seconds
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_TOP);
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_TOP);
                                    robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
                                }
                            })
                            .build();
                    //red
                    stack_to_backdrop_side = drive.trajectorySequenceBuilder(mid_mark_to_stack.end())
                            .lineToConstantHeading(new Vector2d(-37, -62.5))
                            .lineToConstantHeading(new Vector2d(18, -62.5))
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
                            .addTemporalMarker(0.4, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intake.setPower(-0.1f);
                                }
                            })
                            .addTemporalMarker(0.5, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DEPO);
                                    robot.intake.setPower(1f);
                                }
                            })
                            .addTemporalMarker(0.65, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_OPEN);
                                }
                            })
                            .addTemporalMarker(0.75, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intake.setPower(0f);
                                }
                            })
                            .addTemporalMarker(0.9, 0.0, () -> {
                                if(!isPathPlanning) {
                                    robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_CLOSE);
                                    robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_CLOSE);
                                }
                            })
                            .addTemporalMarker(0.99, 0.0, () -> {
                                if(!isPathPlanning) {
                                    robot.intake.setPower(0f);
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                                }
                            })
                            .build();
                    //red
                    backdrop_side_to_drop_right = drive.trajectorySequenceBuilder(stack_to_backdrop_side.end()).setReversed(true)
                            .splineTo(new Vector2d(50.5, -44), Math.toRadians(0))
                            .addTemporalMarker(0.2, 0.0, () -> {
                                if(!isCycle) target = CenterStageConstants.AUTO_SLIDES + 250;
                                else  target = CenterStageConstants.AUTO_SLIDES + 300;
                            })
                            .addTemporalMarker(0.7,0,() ->{
                                if (!isPathPlanning) {
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_LEFT_EXTREME);
                                }
                            })
                            .waitSeconds(0.25)
                            .build();

                    //red
                    backdrop_side_to_drop_left = drive.trajectorySequenceBuilder(stack_to_backdrop_side.end()).setReversed(true)
                            .splineTo(new Vector2d(51, -32), Math.toRadians(0))
                            .addTemporalMarker(0.2, 0.0, () -> {
                                if(!isCycle) target = CenterStageConstants.AUTO_SLIDES+100;
                                else  target = CenterStageConstants.AUTO_SLIDES+300;
                            })
                            .addTemporalMarker(0.7,0,() ->{
                                if (!isPathPlanning) {
                                    if (!isCycle) {
                                        robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
                                        robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_LEFT);
                                    } else {
                                        robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
                                        robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_LEFT_EXTREME);
                                    }
                                }
                            })
                            .waitSeconds(0.25)
                            .build();
                    //red
                    backdrop_side_to_drop_mid = drive.trajectorySequenceBuilder(stack_to_backdrop_side.end()).setReversed(true)
                            .splineTo(new Vector2d(50.75, -38.5),Math.toRadians(0))
                            .addTemporalMarker(0.2, 0.0, () -> {
                                if(!isCycle) target = CenterStageConstants.AUTO_SLIDES+150;
                                else  target = CenterStageConstants.AUTO_SLIDES+300;
                            })
                            .addTemporalMarker(0.7,0,() ->{
                                if (!isPathPlanning) {
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_LEFT_EXTREME);
                                }
                            })
                            .waitSeconds(0.25)
                            .build();
                    //red
                    drop_to_stack = drive.trajectorySequenceBuilder(backdrop_side_to_drop_right.end())
                            .lineToConstantHeading(new Vector2d(18, -62.5))
                            .lineToConstantHeading(new Vector2d(-37, -62.5),
                                    SampleMecanumDrive.getVelocityConstraint(DriveConstants.MAX_VEL*0.8, Math.toRadians(70), DriveConstants.TRACK_WIDTH),
                                    SampleMecanumDrive.getAccelerationConstraint(35))
                            .lineToConstantHeading(new Vector2d(-54,-38))
                            .lineToConstantHeading(new Vector2d(-57,-38))
                            .addTemporalMarker(0.0, () -> {
                                if(!isPathPlanning) {
                                    target = CenterStageConstants.AUTO_SLIDES + 300;
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                                }
                            })
                            .addTemporalMarker(0.1,0, () -> {
                                if(!isPathPlanning) {
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                                }
                            })
                            .addTemporalMarker(0.15,0, () -> {
                                if(!isPathPlanning) {
                                    target = CenterStageConstants.INIT;
                                }
                            })
                            .addTemporalMarker(0.7,0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_3AND4);
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_3AND4);
                                    robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
                                }
                            })
                            .build();

                    //red
                    stack_to_backdrop_side_1 = drive.trajectorySequenceBuilder(drop_to_stack.end())
                            .lineToConstantHeading(new Vector2d(-37, -61.5))
                            .lineToConstantHeading(new Vector2d(18, -61.5),
                                    SampleMecanumDrive.getVelocityConstraint(0.8*DriveConstants.MAX_VEL, Math.toRadians(70), DriveConstants.TRACK_WIDTH),
                                    SampleMecanumDrive.getAccelerationConstraint(35))
                            .addTemporalMarker(0.1, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_MIDDLE);
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                                    robot.intake.setPower(-0.1f);
                                }
                            })
                            .addTemporalMarker(0.15,0.0,() -> {
                                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                            })
                            .addTemporalMarker(0.25, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DEPO);
                                    robot.intake.setPower(1f);
                                }
                            })
                            .addTemporalMarker(0.5, 0.0,() -> {
                                if(!isPathPlanning) {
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
                                    robot.intake.setPower(0f);
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                                }
                            })
                            .build();
                    //red
                    drop_to_park_near = drive.trajectorySequenceBuilder(backdrop_side_to_drop_mid.end())
                            .strafeRight(1)
                            .lineToConstantHeading(new Vector2d(48, -64))
                            .build();
                    //red
                    drop_to_park_far = drive.trajectorySequenceBuilder(backdrop_side_to_drop_mid.end())
                            .strafeRight(1)
                            .lineToConstantHeading(new Vector2d(48.3, -14.5))
                            .build();
                    //red
                    drop_to_park_mid = drive.trajectorySequenceBuilder(backdrop_side_to_drop_mid.end())
                            .strafeRight(1)
                            .lineToConstantHeading(new Vector2d(48, -38))
                            .build();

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

            if (isPathPlanning) {
                pos = "LEFT"; //force to setup team element position when path planning.
            } else {
                    if (redSide.position == PipelineRedStackSide.Position.LEFT) pos = "LEFT";
                    else if (redSide.position == PipelineRedStackSide.Position.MIDDLE) pos = "MID";
                    else if (redSide.position == PipelineRedStackSide.Position.RIGHT) pos = "RIGHT";

            }
            if (isStopRequested()) return;


            waitTimer1.reset();
            currentState = State.WAIT0;

            while (opModeIsActive() && !isStopRequested()) {
                switch (currentState) {
                    case WAIT0:
                        if (pos == "MID") {
                            drive.followTrajectorySequenceAsync(park_to_mark_mid);
                        } else if (pos == "RIGHT") {
                            drive.followTrajectorySequenceAsync(park_to_mark_right);
                        } else if (pos == "LEFT") {
                            drive.followTrajectorySequenceAsync(park_to_mark_left);
                        }
                        currentState = State.PARK_TO_MARK;
                        waitTimer1.reset();
                        break;
                    case PARK_TO_MARK:
                        //slowly push out purple pixel here
                        if (!isPathPlanning && !isRed && robot.purplePixelDropper.getPosition() < (CenterStageConstants.PURPLERIGHTOUT - (15/255f)) && pos != "MID") {
                            int temp = (int) (waitTimer1.milliseconds() / 35);
                            if(pos == "LEFT") temp = (int) (waitTimer1.milliseconds() / 65);
                            robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLERIGHTOUT + ((1 * temp) / 255f));
                        }
                        else if(!isPathPlanning && isRed && robot.purplePixelDropper.getPosition() > (CenterStageConstants.PURPLERIGHTOUT + (15/255f))){
                            int temp = (int) (waitTimer1.milliseconds() / 35);
                            if(pos == "RIGHT") temp = (int) (waitTimer1.milliseconds() / 65);
                            robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLERIGHTIN - ((1 * temp) / 255f));
                        }
                        if ((isPathPlanning && waitTimer1.milliseconds() >= 2000) || !drive.isBusy()) {
                            if(!isPathPlanning && !isRed) {
                                robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLELEFTOUT);
                            }else if (!isPathPlanning && isRed){
                                robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLERIGHTOUT);
                            }
                            if (pos == "MID") {
                                drive.followTrajectorySequenceAsync(mid_mark_to_stack);
                            } else if (pos == "RIGHT") {
                                drive.followTrajectorySequenceAsync(right_mark_to_stack);
                            } else if (pos == "LEFT") {
                                drive.followTrajectorySequenceAsync(left_mark_to_stack);
                            }
                            currentState = State.MARK_TO_STACK;
                            waitTimer1.reset();
                        }
                        break;
                    case MARK_TO_STACK:
                        if(isPathPlanning || (waitTimer1.milliseconds() >= 2500 && waitTimer1.milliseconds() < 2500)) {
                            if (!isPathPlanning) {
                                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                            }
                        }
                        if ((isPathPlanning && waitTimer1.milliseconds() >= 2500) ||
                                (!isPathPlanning && (robot.intakeSensor.getVoltage() < 2.0 || waitTimer1.milliseconds() > 5000))) {
                            waitTimer1.reset();
                            drive.followTrajectorySequenceAsync(stack_to_backdrop_side);
                            currentState = State.STACK_TO_BACKDROP_SIDE;
                        }
                        break;
                    case STACK_TO_BACKDROP_SIDE:
                        if ((isPathPlanning && waitTimer1.milliseconds() >=3000) || !drive.isBusy()){
                            waitTimer1.reset();
                            currentState = State.WAIT1;
                        }
                        break;
                    case WAIT1:
                        if ((isCycle) || (
                                !isCycle && waitTimer1.seconds() >= waitToBackDropSec)){
                            if (!isCycle) {
                                if (pos == "MID") {
                                    drive.followTrajectorySequenceAsync(backdrop_side_to_drop_mid);
                                } else if (pos == "RIGHT") {
                                    drive.followTrajectorySequenceAsync(backdrop_side_to_drop_right);
                                } else if (pos == "LEFT") {
                                    drive.followTrajectorySequenceAsync(backdrop_side_to_drop_left);
                                }
                            } else { //drop cycled pixel at different location
                                telemetry.addData("STATE","REACHED");
                                telemetry.update();
                                if (pos == "MID") {
                                    if(isRed) drive.followTrajectorySequenceAsync(backdrop_side_to_drop_right);
                                    else drive.followTrajectorySequenceAsync(backdrop_side_to_drop_mid);
                                } else if (pos == "RIGHT") {
                                    if(isRed) drive.followTrajectorySequenceAsync(backdrop_side_to_drop_mid);
                                    else drive.followTrajectorySequenceAsync(backdrop_side_to_drop_mid);
                                } else if (pos == "LEFT") {
                                    if(isRed) drive.followTrajectorySequenceAsync(backdrop_side_to_drop_right);
                                    else drive.followTrajectorySequenceAsync(backdrop_side_to_drop_mid);
                                }
                            }
                            waitTimer1.reset();
                            currentState = State.DROP_CYCLE_ONTO_BACKDROP;
                        }
                        break;
                    case DROP_CYCLE_ONTO_BACKDROP:
                        if(isPathPlanning || !drive.isBusy()){
                            waitTimer1.reset();
                            currentState = State.WAIT3;
                        }
                        break;
                    case WAIT3:
                        if(!isPathPlanning){
                            robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                            robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
                            target = CenterStageConstants.AUTO_SLIDES+200;
                        }
                        if ((isPathPlanning && waitTimer1.milliseconds() > 3000) || waitTimer1.milliseconds() >= 1000){
                            if(skipCycle || isCycle || overallTimer.seconds() >= 19 ) {
                                if (isParkNear) {
                                    drive.followTrajectorySequenceAsync(drop_to_park_near);
                                } else if (isParkFar) {
                                    drive.followTrajectorySequenceAsync(drop_to_park_far);
                                } else {
                                    drive.followTrajectorySequenceAsync(drop_to_park_mid);
                                }
                                waitTimer1.reset();
                                currentState = State.PARK;
                            }else {
                                if(!isRed){
                                    if(pos == "MID") drive.followTrajectorySequenceAsync(drop_to_stack_mid);
                                    else if(pos == "LEFT") drive.followTrajectorySequenceAsync(drop_to_stack_left);
                                    else drive.followTrajectorySequenceAsync(drop_to_stack_right);
                                } else {
                                    drive.followTrajectorySequenceAsync(drop_to_stack);
                                }
                                waitTimer1.reset();
                                currentState = State.GO_GET_CYCLE;
                            }
                        }
                        break;
                    case GO_GET_CYCLE:
                        isCycle = true;
                        if ((isPathPlanning && waitTimer1.milliseconds()>3000) || !drive.isBusy()) {
                            waitTimer1.reset();
                            drive.followTrajectorySequenceAsync(stack_to_backdrop_side_1);
                            currentState = State.STACK_TO_BACKDROP_SIDE;
                        }
                        break;
                    case PARK:
                        if ((isPathPlanning && waitTimer1.milliseconds()>6000) || !drive.isBusy()) {
                            currentState = State.IDLE;
                        }
                        break;
                    case IDLE:
                        break;
                }
                drive.update();
                if (!isPathPlanning) {
                    updateSlides();
                    updatehSlides();
                    robot.droneLauncher.setPosition(CenterStageConstants.DRONE_REST);

                    if (bruhwhyamihere == true && System.currentTimeMillis() - timestampbruhwhyamihere > 300) {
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

                        bruhwhyamihere = false;
                    }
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
