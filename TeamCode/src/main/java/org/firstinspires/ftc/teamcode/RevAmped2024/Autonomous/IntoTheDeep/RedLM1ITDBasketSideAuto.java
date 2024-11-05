package org.firstinspires.ftc.teamcode.RevAmped2024.Autonomous.IntoTheDeep;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;

import revAmped.components.Delays.DelayManager;
import revAmped.components.ITDMechanisms.AutonomousRobotMethods;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.linear.util.SelectLinear;

@Autonomous(name = "RedLM1ITDBasketSideAuto",group = "Game")
public class RedLM1ITDBasketSideAuto extends LinearOpMode {
    private RobotRevampedITD robot;
    private Follower follower;

    private SelectLinear autoSelector;
    private boolean cycling = false;

    ElapsedTime overallTimer = new ElapsedTime();
    ElapsedTime waitTimer1 = new ElapsedTime();

    DelayManager delays;
    AutonomousRobotMethods methods;

    PathChain initialSpecimenDeposit, nearYellowSampleIntake, nearYellowSampleDepo, farYellowSampleIntake,
            farYellowSampleDepo, middleYellowSampleIntake, middleYellowSampleDepo, farRedSample, middleRedSample,
            nearRedSample, specimenCycleIntake, specimenCycleDepo;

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
        Pose depositSpecimenBasketSide = new Pose(144-20.5,144-85,Math.toRadians(180));
        Pose depositSpecimenFarSide = new Pose(144-20.5,144-57,Math.toRadians(180));
        Pose intakeNearYellowSample = new Pose(144-20.5, 144-121, Math.toRadians(180));
        Pose depositNearYellowSample = new Pose(144-17,144-130,Math.toRadians(180));
        Pose intakeMiddleYellowSample = new Pose(144-20.5,144-131.5,Math.toRadians(180));
        Pose depositMiddleYellowSample = new Pose(144-19.5,144-137.5,Math.toRadians(180));
        Pose intakeFarYellowSample = new Pose(144-21,144-136,Math.toRadians(190));
        Pose depositFarYellowSample = new Pose(144-19.5,144-135.5,Math.toRadians(180));
        Pose fullAxisTraversalHeadingChange = new Pose(144-21,144-22,Math.toRadians(-269.2));
        Pose intakeFarRedSample = new Pose(144-21,144-8,Math.toRadians(170));
        Pose intakeMiddleRedSample = new Pose(144-21,144-12.75,Math.toRadians(180));
        Pose intakeNearRedSample = new Pose(144-21,144-24,Math.toRadians(180));
        Pose getFromHumanPlayer = new Pose(144-21,144-24,Math.toRadians(180));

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
        farRedSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(depositFarYellowSample), new Point(fullAxisTraversalHeadingChange))))
                .setTangentHeadingInterpolation()
                .setPathEndTimeoutConstraint(0)
                .addPath(new Path(new BezierLine(new Point(fullAxisTraversalHeadingChange), new Point(intakeFarRedSample))))
                .setLinearHeadingInterpolation(fullAxisTraversalHeadingChange.getHeading(), intakeFarRedSample.getHeading(), 1.5)
                .setPathEndTimeoutConstraint(0)
                .build();
        middleRedSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeFarRedSample), new Point(intakeMiddleRedSample))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        nearRedSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeMiddleRedSample), new Point(intakeNearRedSample))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        specimenCycleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeNearRedSample), new Point(getFromHumanPlayer))))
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
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Red);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Red);
        follower = new Follower(hardwareMap);
        delays = new DelayManager();
        methods = new AutonomousRobotMethods(robot,delays);

        cycling = AllianceColorInstance.isCycling();

        robot.setBulkReadManual();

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