package org.firstinspires.ftc.teamcode.RevAmped2022.Autonomous;

import static revAmped.GVF.GVFConstants.DESIRED_DISTANCE;
import static revAmped.GVF.GVFConstants.MAX_AUTO_SPEED;
import static revAmped.GVF.GVFConstants.MAX_AUTO_STRAFE;
import static revAmped.GVF.GVFConstants.MAX_AUTO_TURN;
import static revAmped.GVF.GVFConstants.SPEED_GAIN;
import static revAmped.GVF.GVFConstants.STRAFE_GAIN;
import static revAmped.GVF.GVFConstants.TURN_GAIN;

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

import revAmped.components.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;



@Autonomous(group = "drive")
public class BlueCSStackSidePedroWebcam extends LinearOpMode {
    private RobotRevAmpedCS robot;
    private PipelineBlueStackSide blueSide;

    public int target = 0;
    public int targeth = 0;

    private enum Door {
        CLOSE,
        OPEN,
    }

    double APRIL_TAG_X = 30;
    Follower follower;
    double ROBOT_FRONT_LENGTH = 16.3;
    private Path scoreSpikeMark, adjustHeadingFromSpikeMark, backDropToDepo, drop_to_park;
    private Path initialScoreOnSide, initialScoreOnBackdropWall, depoToBackdropWall;
    private Path backDropWallToSpikeDrop, spikeDropToSpike;
    private PathChain initialScoreOnBackdrop, dropToSpike;
    public static double distanceRightSensorToCenter = 6.5;
    public static double distanceWebcamToCenter = 6.5;
    public AutoSensorsPedro sensors;
    /**
     * The variable to store our instance of the AprilTag processor.
     */
    private AprilTagProcessor aprilTag;

    /**
     * The variable to store our instance of the vision portal.
     */
    private VisionPortal visionPortal;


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
        initAprilTag();
        sensors = new AutoSensorsPedro(robot, aprilTag);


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

        Pose startPose = new Pose(7, 33, Math.toRadians(180));

        follower.setStartingPose(startPose);
        spikeMarkGoalPose = new Pose(72 - 38, 35, Math.toRadians(270));
        initialBackdropGoalPose = new Pose(72 - 38, 144 - 25.75, Math.toRadians(270));

        scoreSpikeMark = new Path(new BezierLine(new Point(startPose), new Point(34, 31, Point.CARTESIAN)));
        scoreSpikeMark.setReversed(true);
        scoreSpikeMark.setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(270), 0.8);
        scoreSpikeMark.setPathEndTimeoutConstraint(3);
        scoreSpikeMark.setPathEndHeadingConstraint(0.007);
        scoreSpikeMark.setZeroPowerAccelerationMultiplier(2);

        adjustHeadingFromSpikeMark = new Path(new BezierLine(scoreSpikeMark.getLastControlPoint(),
                new Point(33, 25.25, Point.CARTESIAN)));
        adjustHeadingFromSpikeMark.setConstantHeadingInterpolation(Math.toRadians(270));
        adjustHeadingFromSpikeMark.setPathEndHeadingConstraint(0.005);
        //adjustHeadingFromSpikeMark.setZeroPowerAccelerationMultiplier(3);

        initialScoreOnSide = new Path(new BezierLine(adjustHeadingFromSpikeMark.getLastControlPoint(),
                new Point(10.5, 25.25, Point.CARTESIAN)));
        initialScoreOnSide.setConstantHeadingInterpolation(Math.toRadians(270));

        initialScoreOnBackdropWall = new Path(new BezierLine(initialScoreOnSide.getLastControlPoint(),
                new Point(10.5, 100, Point.CARTESIAN)));
        initialScoreOnBackdropWall.setConstantHeadingInterpolation(Math.toRadians(270));

        backDropToDepo = new Path(new BezierLine(initialScoreOnBackdropWall.getLastControlPoint(),
                new Point(72-42.5, 122, Point.CARTESIAN)));
        backDropToDepo.setConstantHeadingInterpolation(Math.toRadians(270));
        backDropToDepo.setPathEndHeadingConstraint(0.005);

        drop_to_park = new Path(new BezierLine(backDropToDepo.getLastControlPoint(),
                new Point(10.5, 120.3, Point.CARTESIAN)));
        drop_to_park.setConstantHeadingInterpolation(Math.toRadians(270));

        depoToBackdropWall = new Path(new BezierLine(backDropToDepo.getLastControlPoint(),
                new Point(10.5, 100, Point.CARTESIAN)));
        depoToBackdropWall.setConstantHeadingInterpolation(Math.toRadians(270));
        depoToBackdropWall.setPathEndHeadingConstraint(0.005);

        backDropWallToSpikeDrop = new Path(new BezierLine(depoToBackdropWall.getLastControlPoint(),
                new Point(10.5, 25.25, Point.CARTESIAN)));
        backDropWallToSpikeDrop.setConstantHeadingInterpolation(Math.toRadians(270));
        backDropWallToSpikeDrop.setPathEndHeadingConstraint(0.005);

        spikeDropToSpike = new Path(new BezierLine(backDropWallToSpikeDrop.getLastControlPoint(),
                new Point(33, 25.25, Point.CARTESIAN)));
        spikeDropToSpike.setConstantHeadingInterpolation(Math.toRadians(270));
        spikeDropToSpike.setPathEndHeadingConstraint(0.005);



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
                        follower.followPath(initialScoreOnSide);
                    }
                    break;

                case STACK_TO_BACKDROP_SIDE:
                    if (!follower.isBusy()) {
                        waitTimer1.reset();
                        currentState = State.WAIT1;
                        follower.followPath(initialScoreOnBackdropWall);
                        sensors.right_sensor_x = true;
                    }
                    break;

                case WAIT1:
                    updateDistanceSensor();
                    if (!follower.isBusy()) {
                        waitTimer1.reset();
                        currentState = State.PRE_DROP_CYCLE_ONTO_BACKDROP;
                        sensors.right_sensor_x = false;
                        sensors.webcam_adjust = true;
                        follower.followPath(initialScoreOnBackdropWall);
                    }
                    break;

                case PRE_DROP_CYCLE_ONTO_BACKDROP:
                    updateWebcam();
                    if (!follower.isBusy()) {
                        waitTimer1.reset();
                        currentState = State.DROP_CYCLE_ONTO_BACKDROP;
                        sensors.webcam_adjust = false;
                        follower.followPath(backDropToDepo);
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
                            follower.followPath(drop_to_park);
                            currentState = State.PARK;
                            waitTimer1.reset();
                        } else {
                            isCycle++;
                            follower.followPath(depoToBackdropWall);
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
                        sensors.right_sensor_x = true;
                        follower.followPath(backDropWallToSpikeDrop);
                    }
                    break;

                case WAIT5:
                    if (!follower.isBusy()) {
                        waitTimer1.reset();
                        currentState = State.WAIT6;
                        sensors.right_sensor_x = false;
                        follower.followPath(spikeDropToSpike);
                    }
                    break;

                case WAIT6:
                    if (!follower.isBusy()) {
                        waitTimer1.reset();
                        currentState = State.STACK_TO_BACKDROP_SIDE;
                        follower.followPath(initialScoreOnSide);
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

    private void updateDistanceSensor() {
        if (sensors.right_sensor_x && (sensors.rightdistance > 0.0)) {
            Pose currentPose = follower.getPose();
            double currentHeading = currentPose.getHeading();
            //double x_dist = (sensors.rightdistance + distanceRightSensorToCenter) * Math.max(Math.abs(Math.cos(currentHeading)), Math.abs(Math.sin(currentHeading)));
            double x_dist = (sensors.rightdistance + distanceRightSensorToCenter);
            telemetry.addData("sRight", x_dist);
            telemetry.addData("pose.X", currentPose.getX());
            telemetry.update();
            sleep(2000);
            follower.setXOffset(x_dist - currentPose.getX());
        }
    }

    private void updateWebcam() {
        if (sensors.webcam_target_found) {
            // Determine heading, range and Yaw (tag image rotation) error so we can use them to control the robot automatically.
            double rangeError = (sensors.webcamPose.range - DESIRED_DISTANCE);
            double headingError = sensors.webcamPose.bearing;
            double yawError = sensors.webcamPose.yaw;

            // Use the speed and turn "gains" to calculate how we want the robot to move.
            double ddrive = com.qualcomm.robotcore.util.Range.clip(rangeError * SPEED_GAIN, -MAX_AUTO_SPEED, MAX_AUTO_SPEED);
            double turn = com.qualcomm.robotcore.util.Range.clip(headingError * TURN_GAIN, -MAX_AUTO_TURN, MAX_AUTO_TURN);
            double strafe = com.qualcomm.robotcore.util.Range.clip(-yawError * STRAFE_GAIN, -MAX_AUTO_STRAFE, MAX_AUTO_STRAFE);


            moveRobot(ddrive, strafe, turn);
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
    public void moveRobot(double x, double y, double yaw) {
        // Calculate wheel powers.
        double leftBackPower    =  x -y -yaw;
        double rightBackPower   =  x +y +yaw;
        double leftFrontPower     =  x +y -yaw;
        double rightFrontPower    =  x -y +yaw;

        follower.setMotorPowers(leftFrontPower, leftBackPower, rightBackPower, rightFrontPower);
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

    private void initAprilTag() {

        // Create the AprilTag processor.
        aprilTag = new AprilTagProcessor.Builder()
                //.setDrawAxes(false)
                //.setDrawCubeProjection(false)
                //.setDrawTagOutline(true)
                // .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(AprilTagGameDatabase.getCenterStageTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)

                // == CAMERA CALIBRATION ==
                // If you do not manually specify calibration parameters, the SDK will attempt
                // to load a predefined calibration for your camera.
                // get these values by running opencv-python, file name camera.py with 1280x720 res
                .setLensIntrinsics(1046.846, 1108.509, 609.985, 675.995)
                // ... these parameters are fx, fy, cx, cy.

                .build();

        // Create the vision portal by using a builder.
        VisionPortal.Builder builder = new VisionPortal.Builder();

        // Set the camera (webcam vs. built-in RC phone camera).
//        if (USE_WEBCAM) {
        builder.setCamera(hardwareMap.get(WebcamName.class, "webcam"));
//        } else {
//            builder.setCamera(BuiltinCameraDirection.BACK);
//        }

        // Choose a camera resolution. Not all cameras support all resolutions.
        //builder.setCameraResolution(new Size(640, 480));

        // Enable the RC preview (LiveView).  Set "false" to omit camera monitoring.
        //builder.enableCameraMonitoring(true);

        // Set the stream format; MJPEG uses less bandwidth than default YUY2.
        //builder.setStreamFormat(VisionPortal.StreamFormat.YUY2);

        // Choose whether or not LiveView stops if no processors are enabled.
        // If set "true", monitor shows solid orange screen if no processors enabled.
        // If set "false", monitor shows camera view without annotations.
        //builder.setAutoStopLiveView(false);

        // Set and enable the processor.
        builder.addProcessor(aprilTag);

        // Build the Vision Portal, using the above settings.
        visionPortal = builder.build();

        // Disable or re-enable the aprilTag processor at any time.
        //visionPortal.setProcessorEnabled(aprilTag, true);

    }   // end method initAprilTag()

}

