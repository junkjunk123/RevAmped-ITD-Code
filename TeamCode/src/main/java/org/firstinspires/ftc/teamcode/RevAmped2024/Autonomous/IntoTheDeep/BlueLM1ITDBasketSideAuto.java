package org.firstinspires.ftc.teamcode.RevAmped2024.Autonomous.IntoTheDeep;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierCurve;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;

import revAmped.components.Delays.DelayManager;
import revAmped.components.ITDMechanisms.AutonomousRobotMethods;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.linear.util.SelectLinear;

@Autonomous(name = "BlueLM1ITDBasketSideAuto",group = "Game")
public class BlueLM1ITDBasketSideAuto extends LinearOpMode {
    private RobotRevampedITD robot;
    private Follower follower;
    private boolean cycling = false;

    ElapsedTime overallTimer = new ElapsedTime();
    ElapsedTime waitTimer1 = new ElapsedTime();

    private DelayManager delays;
    private AutonomousRobotMethods methods;

    PathChain initialSpecimenDeposit, nearYellowSampleIntake, nearYellowSampleDepo, farYellowSampleIntake,
            farYellowSampleDepo, middleYellowSampleIntake, middleYellowSampleDepo, farBlueSample, middleBlueSample,
            nearBlueSample, specimenCycleIntake, specimenCycleDepo;
    
    public enum AutoState {
        SPECIMEN_SCORE,
        FIRST_SAMPLE_INTAKE,
        FIRST_SAMPLE_DEPO,
        SECOND_SAMPLE_INTAKE,
        SECOND_SAMPLE_DEPO,
        THIRD_SAMPLE_INTAKE,
        THIRD_SAMPLE_DEPO,
        FOURTH_SAMPLE_INTAKE,
        FOURTH_SAMPLE_TO_SPECIMEN,
        FIFTH_SAMPLE_INTAKE,
        FIFTH_SAMPLE_TO_SPECIMEN,
        SIXTH_SAMPLE_INTAKE,
        SIXTH_SAMPLE_TO_SPECIMEN,
        SUBMERSIBLE_CYCLE_INTAKE_WITHOUT_WEBCAM,
        SUBMERSIBLE_CYCLE_INTAKE_WITH_WEBCAM,
        SUBMERSIBLE_CYCLE_DEPO,
        PARK;
    }

    private AutoState state = AutoState.SPECIMEN_SCORE;

    public void buildPaths() {
        Pose startPose = new Pose(8,85,0);
        Pose depositSpecimenBasketSide = new Pose(20.5,85,0);
        Pose depositSpecimenFarSide = new Pose(20.5,57,0);
        Pose intakeNearYellowSample = new Pose(20.5, 121, 0);
        Pose depositNearYellowSample = new Pose(17,130,0);
        Pose intakeMiddleYellowSample = new Pose(20.5,131.5,0);
        Pose depositMiddleYellowSample = new Pose(19.5,137.5,0);
        Pose intakeFarYellowSample = new Pose(21,136,Math.toRadians(10));
        Pose depositFarYellowSample = new Pose(19.5,135.5,0);
        Pose fullAxisTraversalHeadingChange = new Pose(21,22,Math.toRadians(-89.2));
        Pose intakeFarBlueSample = new Pose(21,8,Math.toRadians(350));
        Pose intakeMiddleBlueSample = new Pose(21,12.75,0);
        Pose intakeNearBlueSample = new Pose(21,24,0);
        Pose getFromHumanPlayer = new Pose(21,24,0);

        initialSpecimenDeposit = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(startPose), new Point(depositSpecimenBasketSide))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        nearYellowSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(depositSpecimenBasketSide), new Point(intakeNearYellowSample))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        nearYellowSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeNearYellowSample), new Point(depositNearYellowSample))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        middleYellowSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(depositNearYellowSample), new Point(intakeMiddleYellowSample))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        middleYellowSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeNearYellowSample), new Point(depositMiddleYellowSample))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        farYellowSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(depositMiddleYellowSample), new Point(intakeFarYellowSample))))
                .setLinearHeadingInterpolation(Math.toRadians(180), intakeFarYellowSample.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        farYellowSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeFarYellowSample), new Point(depositFarYellowSample))))
                .setLinearHeadingInterpolation(Math.toRadians(180), intakeFarYellowSample.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        farBlueSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(depositFarYellowSample), new Point(fullAxisTraversalHeadingChange))))
                .setTangentHeadingInterpolation()
                .setPathEndTimeoutConstraint(0)
                .addPath(new Path(new BezierLine(new Point(fullAxisTraversalHeadingChange), new Point(intakeFarBlueSample))))
                .setLinearHeadingInterpolation(fullAxisTraversalHeadingChange.getHeading(), intakeFarBlueSample.getHeading(), 1.5)
                .setPathEndTimeoutConstraint(0)
                .build();
        middleBlueSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeFarBlueSample), new Point(intakeMiddleBlueSample))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        nearBlueSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeMiddleBlueSample), new Point(intakeNearBlueSample))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        specimenCycleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeNearBlueSample), new Point(getFromHumanPlayer))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        specimenCycleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(getFromHumanPlayer), new Point(depositSpecimenFarSide))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
    }

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Blue);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Blue);
        follower = new Follower(hardwareMap);
        delays = new DelayManager();
        methods = new AutonomousRobotMethods(robot, delays);

        cycling = AllianceColorInstance.isCycling();

        robot.setBulkReadManual();

        buildPaths();

        telemetry.addData("Cycling",cycling);
        telemetry.update();

        waitForStart();

        overallTimer.reset();

        while (opModeIsActive() && !isStopRequested()) {
            robot.clearBulkCache();
            follower.update();

            switch (state) {
                case SPECIMEN_SCORE:
                    state = AutoState.SUBMERSIBLE_CYCLE_DEPO;
                    break;
                case SUBMERSIBLE_CYCLE_DEPO:
                    break;
                case FIRST_SAMPLE_INTAKE:
                    break;
                case FIRST_SAMPLE_DEPO:
                    break;
                case SECOND_SAMPLE_INTAKE:
                    break;
                case SECOND_SAMPLE_DEPO:
                    break;
                case THIRD_SAMPLE_INTAKE:
                    break;
                case THIRD_SAMPLE_DEPO:
                    break;
                case PARK:
                    if (follower.atParametricEnd()) {
                        robot.prepareForTeleOp(follower.getPose());
                    }
            }
        }
    }
}