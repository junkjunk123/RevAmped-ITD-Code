package org.firstinspires.ftc.teamcode.RevAmped2022.Autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.RevAmped2022.Utils.sensors.PipelineBlueStackSide;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.CSAutoSensorsPedro;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.CSAutoSensorsPedro;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;

import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;

@Autonomous(group = "drive")
@Disabled
public class BlueCSStackSidePedroPathingAuto extends LinearOpMode {
    private RobotRevAmpedCS robot;
    private OpenCvCamera webcam;
    private PipelineBlueStackSide blueSide;

    public int target = 0;
    public int targeth = 0;

    private enum Door {
        CLOSE,
        OPEN,
    }

    Follower follower;
    double ROBOT_FRONT_LENGTH = 16.3;
    private Path scoreSpikeMark, adjustHeadingFromSpikeMark, backDropToDepo, drop_to_park;
    private PathChain initialScoreOnBackdrop, dropToSpike;
    public static double distanceRightSensorToCenter = 6.5;


    private Pose spikeMarkGoalPose, initialBackdropGoalPose;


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
        PRE_DROP_CYCLE_ONTO_BACKDROP,
        DROP_CYCLE_ONTO_BACKDROP,
        DROP_CYCLE_ONTO_BACKDROP_WAIT1,
        DROP_CYCLE_ONTO_BACKDROP_WAIT2,

        GO_GET_CYCLE,
        STACK_TO_PARK_1,
        PARK_TO_BACK_DROP_1,
    }

    State currentState = State.WAIT0;
    boolean isPathPlanning = false;
    String pos = "MID";
    int isCycle = 0; // update to true after get cycle

    @Override
    public void runOpMode() throws InterruptedException {
        if (!isPathPlanning) {
            robot = new RobotRevAmpedCS(this);
        } else {
            robot = null;
        }
        follower = new Follower(hardwareMap);
        // Camera Init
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
        boolean isRed = false;
        double waitToBackDropSec = 0.0;
        String parking = "Near";
        boolean isParkNear = true, isParkFar = true, isParkMid = true;
        boolean skipCycle = false;

        telemetry.addData("Red Alliance?", isRed);
        telemetry.addData("Wait to go to BackDrop (second): ", waitToBackDropSec);
        telemetry.addData("Park ", parking);
        telemetry.addData("Skip Cycle ?", skipCycle);
        telemetry.addData("Mode", "waiting for start");
        telemetry.update();



//            blueSide = new PipelineBlueStackSide();
//            webcam.setPipeline(blueSide);

            Pose startPose = new Pose(7, 33, Math.toRadians(180));

            follower.setStartingPose(startPose);
            spikeMarkGoalPose = new Pose(72 - 38, 35, Math.toRadians(270));
            initialBackdropGoalPose = new Pose(72 - 38, 144 - 25.75, Math.toRadians(270));

            scoreSpikeMark = new Path(new BezierLine(new Point(startPose), new Point(34, 31, Point.CARTESIAN)));
            scoreSpikeMark.setReversed(true);
            scoreSpikeMark.setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(270), 0.8);
            scoreSpikeMark.setPathEndTimeoutConstraint(0);
            scoreSpikeMark.setPathEndHeadingConstraint(0.007);
            scoreSpikeMark.setZeroPowerAccelerationMultiplier(2);

            adjustHeadingFromSpikeMark = new Path(new BezierLine(scoreSpikeMark.getLastControlPoint(), new Point(33, 25.25, Point.CARTESIAN)));
            adjustHeadingFromSpikeMark.setConstantHeadingInterpolation(Math.toRadians(270));
            adjustHeadingFromSpikeMark.setPathEndHeadingConstraint(0.005);
            //adjustHeadingFromSpikeMark.setZeroPowerAccelerationMultiplier(3);

            initialScoreOnBackdrop = follower.pathBuilder()
                    .addPath(new BezierLine(adjustHeadingFromSpikeMark.getLastControlPoint(), new Point(10.5, 25.25, Point.CARTESIAN)))
                    .setConstantHeadingInterpolation(Math.toRadians(270))
                    .addPath(new BezierLine(new Point(10.5, 25.25, Point.CARTESIAN), new Point(10.5, 105, Point.CARTESIAN)))
                    .setConstantHeadingInterpolation(Math.toRadians(270))
                    .setPathEndTimeoutConstraint(2.5)
                    .build();

            backDropToDepo = new Path(new BezierLine(new Point(10.5, 105, Point.CARTESIAN), new Point(72-42.5, 122, Point.CARTESIAN)));
            backDropToDepo.setConstantHeadingInterpolation(Math.toRadians(270));
            backDropToDepo.setPathEndHeadingConstraint(0.005);

            drop_to_park = new Path(new BezierLine(new Point(72-42.5, 122, Point.CARTESIAN), new Point(10.5, 72+48.3, Point.CARTESIAN)));
            drop_to_park.setConstantHeadingInterpolation(Math.toRadians(270));

            dropToSpike = follower.pathBuilder()
                .addPath(new BezierLine(new Point(72-42.5, 122, Point.CARTESIAN), new Point(10.5, 105, Point.CARTESIAN)))
                .setConstantHeadingInterpolation(Math.toRadians(270))
                .addPath(new BezierLine(new Point(10.5, 105, Point.CARTESIAN), new Point(10.5, 25.25, Point.CARTESIAN)))
                .setConstantHeadingInterpolation(Math.toRadians(270))
                .addPath(new BezierLine(new Point(10.5, 25.25, Point.CARTESIAN), new Point(33, 25.25, Point.CARTESIAN)))
                .setConstantHeadingInterpolation(Math.toRadians(270))
                    .addPath(new BezierLine(new Point(33, 25.25, Point.CARTESIAN), new Point(33, 25.25, Point.CARTESIAN)))
                .setPathEndTimeoutConstraint(5)
                .build();


        if (!isPathPlanning) {
            robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
            robot.slides.resetPosition();
        }

        sleep(2000);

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


        waitTimer1.reset();
        currentState = State.WAIT0;

        telemetry.addData("starting", pos);
        telemetry.update();
        follower.setMaxPower(0.8);
        follower.followPath(scoreSpikeMark);

        while (opModeIsActive() && !isStopRequested()) {
            follower.update();
            telemetry.addData("state", currentState);
            telemetry.update();
            switch (currentState) {
                case WAIT0:
                    currentState = State.PARK_TO_MARK;
                    waitTimer1.reset();
                    break;
                case PARK_TO_MARK:
                    //slowly push out purple pixel here
                    if (!isPathPlanning && !isRed && robot.purplePixelDropper.getPosition() < (CenterStageConstants.PURPLELEFTOUT - (15 / 255f)) && pos != "MID") {
                        int temp = (int) (waitTimer1.milliseconds() / 35);
                        if (pos == "LEFT") temp = (int) (waitTimer1.milliseconds() / 65);
                        robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLELEFTIN + ((1 * temp) / 255f));
                    }
                    if ((isPathPlanning && waitTimer1.milliseconds() >= 2000) || !follower.isBusy()) {
                        if (!isPathPlanning && !isRed) {
                            robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLELEFTOUT);
                        } else if (!isPathPlanning && isRed) {
                            robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLERIGHTOUT);
                        }
                        follower.followPath(adjustHeadingFromSpikeMark);

                        currentState = State.MARK_TO_STACK;
                        waitTimer1.reset();
                    }
                    break;
                case MARK_TO_STACK:
                    if ((isCycle==0 && (waitTimer1.milliseconds() >= 1000)) || (isCycle>0 && (waitTimer1.milliseconds() >= 3000))) {
                        //robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_TOP);
                        //robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_TOP);
                        //robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
                        currentState = State.MARK_TO_STACK_1;
                        waitTimer1.reset();
                    }
                    break;
                case MARK_TO_STACK_1:
                    if (isPathPlanning || (waitTimer1.milliseconds() >= 2500 && waitTimer1.milliseconds() < 2500)) {
                        if (!isPathPlanning) {
                          //  robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                          //  robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                        }
                    }
                    if ((isPathPlanning && waitTimer1.milliseconds() >= 2500) ||
                            (!isPathPlanning && (robot.intakeSensor.getVoltage() < 2.0 || !follower.isBusy()))) {
                        waitTimer1.reset();
                        currentState = State.STACK_TO_BACKDROP_SIDE;
                        follower.followPath(initialScoreOnBackdrop);
                    }
                    break;
                case STACK_TO_BACKDROP_SIDE:
                    if (waitTimer1.milliseconds() >= 100) {
                        //robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_MIDDLE);
                        //robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                        waitTimer1.reset();
                        currentState = State.WAIT1;
                    }
                    break;
                case WAIT1:
                    if (waitTimer1.milliseconds() >= 50) {
                        robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                        waitTimer1.reset();
                        currentState = State.WAIT2;
                    }
                    break;
                case WAIT2:
                    if (waitTimer1.milliseconds() >= 150) {
                        robot.intake.setPower(-0.1f);
                        waitTimer1.reset();
                        currentState = State.WAIT3;
                    }
                    break;
                case WAIT3:
                    if (waitTimer1.milliseconds() >= 250) {
                        robot.intake.setPower(-0.1f);
                        waitTimer1.reset();
                        currentState = State.WAIT4;
                    }
                    break;
                case WAIT4:
                    if (waitTimer1.milliseconds() >= 100) {
                        //robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DEPO);
                        robot.intake.setPower(1f);
                        waitTimer1.reset();
                        currentState = State.WAIT5;
                    }
                    break;
                case WAIT5:
                    if (waitTimer1.milliseconds() >= 150) {
                        robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_OPEN);
                        waitTimer1.reset();
                        currentState = State.WAIT6;
                    }
                    break;
                case WAIT6:
                    if (waitTimer1.milliseconds() >= 100) {
                        robot.intake.setPower(0f);
                        waitTimer1.reset();
                        currentState = State.WAIT7;
                    }
                    break;
                case WAIT7:
                    if (waitTimer1.milliseconds() >= 100) {
                        robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_CLOSE);
                        robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_CLOSE);
                        waitTimer1.reset();
                        currentState = State.WAIT8;
                    }
                    break;
                case WAIT8:
                    if (waitTimer1.milliseconds() >= 100) {
                        robot.intake.setPower(0f);
                        robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                        waitTimer1.reset();
                        if (robot.slideSwitch.isTouch()) {
                            target = CenterStageConstants.INIT;
                        }
                        currentState = State.PRE_DROP_CYCLE_ONTO_BACKDROP;
                    }
                    break;
                case PRE_DROP_CYCLE_ONTO_BACKDROP:
                    if (!follower.isBusy()) {
                        waitTimer1.reset();
                        currentState = State.DROP_CYCLE_ONTO_BACKDROP;
                        follower.followPath(backDropToDepo);
                    }
                    break;
                case DROP_CYCLE_ONTO_BACKDROP:
                    if (waitTimer1.milliseconds() >= 200) {
                        //if (isCycle==0) target = CenterStageConstants.AUTO_SLIDES + 175;
                        //else target = CenterStageConstants.AUTO_SLIDES + 300;
                        currentState = State.DROP_CYCLE_ONTO_BACKDROP_WAIT1;
                    }
                    break;
                case DROP_CYCLE_ONTO_BACKDROP_WAIT1:
                    if (waitTimer1.milliseconds() >= 700) {
                        //robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
                        //robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_LEFT_EXTREME);
                        currentState = State.DROP_CYCLE_ONTO_BACKDROP_WAIT2;
                    }
                    break;
                case DROP_CYCLE_ONTO_BACKDROP_WAIT2:
                    if (!follower.isBusy()) {
                        waitTimer1.reset();
                        currentState = State.WAIT9;
                    }
                    break;
                case WAIT9:
                    if (!isPathPlanning) {
                        //robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                        //robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
                    }
                    if ((isPathPlanning && waitTimer1.milliseconds() > 3000) || waitTimer1.milliseconds() >= 1000) {
                        if (skipCycle) {
                            follower.followPath(drop_to_park);
                            currentState = State.PARK;
                            waitTimer1.reset();
                        } else {
                            isCycle++;
                            /*
                            if (follower.sensors.right_sensor_x && follower.sensors.rightdistance > 0) {
                                Pose currentPose = follower.getPose();
                                double currentHeading = currentPose.getHeading();
                                double x_dist =
                                  (follower.sensors.rightdistance + distanceRightSensorToCenter) * Math.max(Math.abs(Math.cos(currentHeading)), Math.abs(Math.sin(currentHeading)));
                                follower.setXOffset(x_dist - currentPose.getX());
                            }

                             */
                            follower.followPath(dropToSpike);
                            currentState = State.MARK_TO_STACK;
                            waitTimer1.reset();
                            if (isCycle > 1) {
                                skipCycle = true;
                            }
                        }
                    }
                    break;
                case GO_GET_CYCLE:
                    isCycle = 2;
                    if ((isPathPlanning && waitTimer1.milliseconds() > 3000) || !follower.isBusy()) {
                        waitTimer1.reset();
                        currentState = State.STACK_TO_BACKDROP_SIDE;
                    }
                    break;
                case PARK:
                    if ((isPathPlanning && waitTimer1.milliseconds() > 6000) || !follower.isBusy()) {
                        currentState = State.IDLE;
                    }
                    break;
                case IDLE:
                    break;
            }
            if (!isPathPlanning) {
                //updateSlides();
                //updatehSlides();
            }
            robot.close();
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
