package org.firstinspires.ftc.teamcode.RevAmped2022.Autonomous;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.RevAmped2022.Utils.sensors.PipelineBlueStackSide;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.AutoSensorsPedro;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;
import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import revAmped.GVF.GVFFollower;
import revAmped.GVF.GVFFunction;
import revAmped.GVF.ObstacleList;
import revAmped.GVF.StopPoint;
import revAmped.GVF.StopPointList;
import revAmped.components.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;


@Autonomous(group = "drive")
public class BlueCSStackSideGVF extends LinearOpMode {
    private RobotRevAmpedCS robot;
    private PipelineBlueStackSide blueSide;

    public int target = 0;
    public int targeth = 0;

    private enum Door {
        CLOSE,
        OPEN,
    }

    double APRIL_TAG_X = 30;
    GVFFollower follower;
    double ROBOT_FRONT_LENGTH = 16.3;
    private GVFFunction scoreSpikeMark, adjustHeadingFromSpikeMark, backDropToDepo, drop_to_park;
    private GVFFunction initialScoreOnSide, initialScoreOnBackdropWall, depoToBackdropWall;
    private GVFFunction backDropWallToSpikeDrop, spikeDropToSpike;
    /**
     * The variable to store our instance of the AprilTag processor.
     */

    /**
     * The variable to store our instance of the vision portal.
     */


    private Pose2d spikeMarkGoalPose, initialBackdropGoalPose;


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
        SampleMecanumDrive drive = new SampleMecanumDrive(hardwareMap);
        follower = new GVFFollower(drive, new ObstacleList());
        // Camera Init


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



        blueSide = new PipelineBlueStackSide();

        Pose2d startPose = new Pose2d(-39, 65, Math.toRadians(180));

        follower.setStartingPose(startPose);
        spikeMarkGoalPose = new Pose2d(-37, 38, Math.toRadians(270));
        StopPointList dummyList = new StopPointList();
         double [] f_x = new double[2];
        f_x[0] = -461.5;
        f_x[1] = -13.5;
        scoreSpikeMark = new LinearGVFFunction(f_x, 0.1, dummyList, spikeMarkGoalPose);

        initialBackdropGoalPose = new Pose2d(-56.75, 39, Math.toRadians(270));
        f_x[0] = 36.106;
        f_x[1] = -0.051;
        adjustHeadingFromSpikeMark = new LinearGVFFunction(f_x, 0.1, dummyList, initialBackdropGoalPose);

        f_x[0] = 106.533;
        f_x[1] = 1.19;
        initialScoreOnSide = new LinearGVFFunction(f_x, 0.1, dummyList, new Pose2d(-37, 62.5, Math.toRadians(270)));

        double [] f_x1 = new double[1];
        f_x1[0] = 62.5;
        initialScoreOnBackdropWall = new LinearGVFFunction(f_x1, 0.1, dummyList, new Pose2d(25, 62.5, Math.toRadians(270)));


        f_x[0] = 82.5;
        f_x[1] = -0.8;
        backDropToDepo = new LinearGVFFunction(f_x, 0.1, dummyList, new Pose2d(50, 42.5, Math.toRadians(270)));

        f_x[0] = 82.5;
        f_x[1] = -0.8;
        drop_to_park = new LinearGVFFunction(f_x, 0.1, dummyList, new Pose2d(48.3, 64, Math.toRadians(270)));

        f_x[0] = 674.85;
        f_x[1] = -12.647;
        depoToBackdropWall = new LinearGVFFunction(f_x, 0.1, dummyList, new Pose2d(18, 62, Math.toRadians(270)));

        f_x1[0] = 62;
        backDropWallToSpikeDrop = new LinearGVFFunction(f_x1, 0.1, dummyList, new Pose2d(-37, 62, Math.toRadians(270)));

        f_x[0] = 100.887;
        f_x[1] = 1.051;
        spikeDropToSpike = new LinearGVFFunction(f_x, 0.1, dummyList, new Pose2d(-56.5, 41.5, Math.toRadians(270)));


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
        follower.followGVF(scoreSpikeMark, false);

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
                        follower.followGVF(adjustHeadingFromSpikeMark);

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
                        follower.followGVF(initialScoreOnSide);
                    }
                    break;

                case STACK_TO_BACKDROP_SIDE:
                    if (!follower.isBusy()) {
                        waitTimer1.reset();
                        currentState = State.WAIT1;
                        follower.followGVF(initialScoreOnBackdropWall);
                    }
                    break;

                case WAIT1:
                    if (!follower.isBusy()) {
                        waitTimer1.reset();
                        currentState = State.PRE_DROP_CYCLE_ONTO_BACKDROP;
                        follower.followGVF(initialScoreOnBackdropWall);
                    }
                    break;

                case PRE_DROP_CYCLE_ONTO_BACKDROP:
                    if (!follower.isBusy()) {
                        waitTimer1.reset();
                        currentState = State.DROP_CYCLE_ONTO_BACKDROP;
                        follower.followGVF(backDropToDepo);
                    }
                    break;

                case DROP_CYCLE_ONTO_BACKDROP:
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
                    if (!follower.isBusy()) {
                        if (skipCycle) {
                            follower.followGVF(drop_to_park);
                            currentState = State.PARK;
                            waitTimer1.reset();
                        } else {
                            isCycle++;
                            follower.followGVF(depoToBackdropWall);
                            currentState = State.GO_GET_CYCLE;
                            waitTimer1.reset();
                            if (isCycle > 1) {
                                skipCycle = true;
                            }
                        }
                    }
                    break;

                case GO_GET_CYCLE:
                    if (!follower.isBusy()) {
                        waitTimer1.reset();
                        currentState = State.WAIT5;
                        follower.followGVF(backDropWallToSpikeDrop);
                    }
                    break;

                case WAIT5:
                    if (!follower.isBusy()) {
                        waitTimer1.reset();
                        currentState = State.WAIT6;
                        follower.followGVF(spikeDropToSpike);
                    }
                    break;

                case WAIT6:
                    if (!follower.isBusy()) {
                        waitTimer1.reset();
                        currentState = State.STACK_TO_BACKDROP_SIDE;
                        follower.followGVF(initialScoreOnSide);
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
