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

//@Photon
@Autonomous(name = "BlueLM1ITDBasketSideAuto",group = "Game")
public class BlueLM1ITDBasketSideAuto extends LinearOpMode {
    private RobotRevampedITD robot;
    private Follower follower;
    private boolean cycling = false;

    ElapsedTime overallTimer = new ElapsedTime();
    ElapsedTime waitTimer1 = new ElapsedTime();

    private DelayManager delays;
    private AutonomousRobotMethods methods;

    PathChain initialSpecimenDeposit;
    PathChain nearYellowSample;
    PathChain furthestYellowSample;
    PathChain farYellowSample;
    PathChain middleYellowSample;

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
        Pose intakeFarYellowSample = new Pose(21,137.5,3);
        Pose depositFarYellowSample = new Pose(19.5,135.5,0);

        initialSpecimenDeposit = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(startPose), new Point(depositSpecimenBasketSide))))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .build();
        nearYellowSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(depositSpecimenBasketSide), new Point(intakeNearYellowSample))))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .addParametricCallback(1, methods::intakePresetSample)
                .addPath(new Path(new BezierLine(new Point(intakeNearYellowSample), new Point(depositNearYellowSample))))
                .build();
        middleYellowSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(depositNearYellowSample), new Point(intakeMiddleYellowSample))))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .addParametricCallback(1, methods::intakePresetSample)
                .addPath(new Path(new BezierLine(new Point(intakeNearYellowSample), new Point(depositMiddleYellowSample))))
                .build();
        farYellowSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(depositMiddleYellowSample), new Point(intakeFarYellowSample))))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .addParametricCallback(1, methods::intakePresetSample)
                .addPath(new Path(new BezierLine(new Point(intakeFarYellowSample), new Point(depositFarYellowSample))))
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