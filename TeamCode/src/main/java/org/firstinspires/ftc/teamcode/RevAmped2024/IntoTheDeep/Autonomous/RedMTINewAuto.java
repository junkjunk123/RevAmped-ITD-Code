package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import static org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.Actions.ITDAutonomousMethods.generateFirstPreloadDepo;
import static org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.Actions.ITDAutonomousMethods.generateInitialPreloadDeposit;
import static org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.Actions.ITDAutonomousMethods.generateSecondPreloadDepo;
import static org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.Actions.ITDAutonomousMethods.generateSubCycleDepo;
import static org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.Actions.ITDAutonomousMethods.generateSubmersibleIntake;
import static org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.Actions.ITDAutonomousMethods.generateThirdSampleDepo;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDWebcamNew;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AutoTeleopCommunication;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDAutonomousActionExecutor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDRevAmpedOpMode;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import java.util.ArrayList;
import java.util.Arrays;

import revAmped.components.PedroEnhancements.AutonomousActionExecuter;
import revAmped.components.PedroEnhancements.AutonomousEnumeratedAction;
import revAmped.components.PedroEnhancements.FollowerManager;

@Autonomous(name = "RedMTISampleNewAuto",group = "Game")
public class RedMTINewAuto extends ITDRevAmpedOpMode {
    private RobotRevampedITD robot;
    private DepositionArm depositionArm;
    private IntakeFourbar intakeFourbar;
    private Follower follower;
    private ITDWebcamNew limelight;
    private FollowerManager followerManager;
    private ITDAutonomousActionExecutor actions;
    private Pose startPose = new Pose(8.8, 118.7, Math.toRadians(315));
    private Pose firstSampleIntake = new Pose(17.25,129.5, Math.toRadians(-15.5));
    private Pose secondSampleIntake = new Pose(20, 133.5, Math.toRadians(-7));
    private Pose thirdSampleIntake = new Pose(20, 135.5, Math.toRadians(13));
    private Pose firstSubIntake = new Pose(59.7, 93.75, Math.toRadians(270));
    private Pose firstSubDepo = new Pose(19.3, 130.5, Math.toRadians(-26));
    private PathChain scorePreload, scoreFirstSample, scoreSecondSample, scoreThirdSample, intakeFromSub1, depoFromSub1, intakeFromSub2, depoFromSub2, intakeFromSub3, depoFromSub3, intakeFromSub4, depoFromSub4, intakeFromSub5, depoFromSub5;

    @Override
    public RobotRevampedITD.OpModeType getOpModeType() {
        return RobotRevampedITD.OpModeType.SAMPLE_AUTO;
    }

    @Override
    public void RevAmpedInit() {
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Red);
        follower = new Follower(hardwareMap, FConstants.class, LConstants.class);
        limelight = new ITDWebcamNew(hardwareMap, "limelight",telemetry);
        depositionArm = new DepositionArm(robot, scheduler.delays, false);
        intakeFourbar = new IntakeFourbar(robot, scheduler.delays);
        AutoTeleopCommunication.setAllianceColor(RobotRevampedITD.AllianceColor.Red);

        followerManager = new FollowerManager(follower) {
            @Override
            public void buildPaths() {
                scorePreload = follower.pathBuilder()
                        .addPath(new Path(new BezierLine(startPose, firstSampleIntake)))
                        .setLinearHeadingInterpolation(startPose.getHeading(), firstSampleIntake.getHeading(), 0.8)
                        .setPathEndTimeoutConstraint(100)
                        .build();
                scoreFirstSample = follower.pathBuilder()
                        .addPath(new Path(new BezierLine(firstSampleIntake, secondSampleIntake)))
                        .setLinearHeadingInterpolation(firstSampleIntake.getHeading(), secondSampleIntake.getHeading(), 0.6)
                        .setPathEndTimeoutConstraint(100)
                        .build();
                scoreSecondSample = follower.pathBuilder()
                        .addPath(new BezierPoint(thirdSampleIntake))
                        .setConstantHeadingInterpolation(thirdSampleIntake.getHeading())
                        .setPathEndTimeoutConstraint(0)
                        .build();
                scoreThirdSample = follower.pathBuilder()
                        .addPath(new BezierPoint(thirdSampleIntake))
                        .setConstantHeadingInterpolation(Math.toRadians(-4))
                        .setPathEndTimeoutConstraint(0)
                        .build();
                intakeFromSub1 = follower.pathBuilder()
                        .addPath(new BezierCurve(thirdSampleIntake, new Pose(59.7, 113.3, firstSubIntake.getHeading()), new Pose(firstSubIntake.getX(), firstSubIntake.getY())))
                        .setTangentHeadingInterpolation()
                        .setPathEndTimeoutConstraint(100)
                        .addPath(new BezierPoint(firstSubIntake))
                        .setPathEndTranslationalConstraint(200)
                        .setConstantHeadingInterpolation(Math.toRadians(270))
                        .setGlobalDeceleration()
                        .setZeroPowerAccelerationMultiplier(5.5)
                        .build();
                depoFromSub1 = follower.pathBuilder()
                        .addPath(new BezierCurve(firstSubIntake, new Pose(60.3, 107.3, firstSubDepo.getHeading()), new Pose(firstSubDepo.getX() - 3, firstSubDepo.getY() + 3, firstSubDepo.getHeading())))
                        .setReversed(true)
                        .setPathEndTimeoutConstraint(100)
                        .setGlobalDeceleration(0.2)
                        .setZeroPowerAccelerationMultiplier(5.5)
                        .build();
                intakeFromSub2 = follower.pathBuilder()
                        .addPath(new BezierCurve(firstSubDepo, new Pose(60.9, 109.6, firstSubIntake.getHeading()), new Pose(firstSubIntake.getX() + 3, firstSubIntake.getY() + 1)))
                        .setLinearHeadingInterpolation(depoFromSub1.getPath(depoFromSub1.size() - 1).getHeadingGoal(1), Math.toRadians(270), 0.75)
                        .setPathEndTranslationalConstraint(100)
                        .setGlobalDeceleration(0.5)
                        .setZeroPowerAccelerationMultiplier(4.5)
                        .build();
                depoFromSub2 = follower.pathBuilder()
                        .addPath(new BezierCurve(firstSubIntake, new Pose(59.7, 113.3, firstSubDepo.getHeading()), new Pose(firstSubDepo.getX() - 3, firstSubDepo.getY() + 4)))
                        .setReversed(true)
                        .setPathEndTimeoutConstraint(100)
                        .setGlobalDeceleration(0.2)
                        .setZeroPowerAccelerationMultiplier(4.5)
                        .build();
                intakeFromSub3 = follower.pathBuilder()
                        .addPath(new BezierCurve(firstSubDepo, new Pose(57.8, 112.9, firstSubIntake.getHeading()), new Pose(firstSubIntake.getX() + 6, firstSubIntake.getY() - 0.5)))
                        .setLinearHeadingInterpolation(depoFromSub2.getPath(depoFromSub2.size() - 1).getHeadingGoal(1), Math.toRadians(270), 0.75)
                        .setPathEndTranslationalConstraint(100)
                        .setGlobalDeceleration(0.5)
                        .setZeroPowerAccelerationMultiplier(4.5)
                        .build();
                depoFromSub3 = follower.pathBuilder()
                        .addPath(new BezierCurve(firstSubIntake, new Pose(56.8, 116.2, firstSubDepo.getHeading()), new Pose(firstSubDepo.getX() - 3, firstSubDepo.getY() + 4)))
                        .setReversed(true)
                        .setPathEndTimeoutConstraint(100)
                        .setGlobalDeceleration(0.2)
                        .setZeroPowerAccelerationMultiplier(5.5)
                        .build();
                intakeFromSub4 = follower.pathBuilder()
                        .addPath(new BezierCurve(firstSubDepo, new Pose(60.3, 107.3, firstSubIntake.getHeading()), new Pose(firstSubIntake.getX(), firstSubIntake.getY() + 3)))
                        .setLinearHeadingInterpolation(depoFromSub3.getPath(depoFromSub3.size() - 1).getHeadingGoal(1), Math.toRadians(270), 0.75)
                        .setPathEndTranslationalConstraint(100)
                        .setGlobalDeceleration()
                        .setZeroPowerAccelerationMultiplier(3.5)
                        .build();
                depoFromSub4 = follower.pathBuilder()
                        .addPath(new BezierCurve(firstSubIntake, new Pose(60.3, 107.3, firstSubDepo.getHeading()), firstSubDepo))
                        .setReversed(true)
                        .setPathEndTimeoutConstraint(100)
                        .setGlobalDeceleration(0.2)
                        .setZeroPowerAccelerationMultiplier(5.5)
                        .build();
                intakeFromSub5 = follower.pathBuilder()
                        .addPath(new BezierCurve(firstSubDepo, new Pose(60.9, 109.6, firstSubIntake.getHeading()), new Pose(firstSubIntake.getX() + 3, firstSubIntake.getY() - 2)))
                        .setTangentHeadingInterpolation()
                        .setGlobalDeceleration()
                        .setPathEndTranslationalConstraint(100)
                        .addPath(new BezierPoint(new Pose(firstSubIntake.getX() + 3, firstSubIntake.getY())))
                        .setPathEndTranslationalConstraint(200)
                        .setConstantHeadingInterpolation(Math.toRadians(270))
                        .setZeroPowerAccelerationMultiplier(5.5)
                        .build();
                depoFromSub5 = follower.pathBuilder()
                        .addPath(new BezierCurve(firstSubIntake, new Pose(60.7, 109.8, firstSubDepo.getHeading()), firstSubDepo))
                        .setReversed(true)
                        .setPathEndTimeoutConstraint(100)
                        .setGlobalDeceleration(0.2)
                        .setZeroPowerAccelerationMultiplier(5.5)
                        .build();
                pathChains = Arrays.asList(scorePreload, scoreFirstSample, scoreSecondSample, scoreThirdSample, intakeFromSub1, depoFromSub1, intakeFromSub2, depoFromSub2, intakeFromSub3, depoFromSub3, intakeFromSub4, depoFromSub4, intakeFromSub5, depoFromSub5);
            }

            @Override
            public void getStartingPose() {
                follower.setStartingPose(startPose);
            }
        };

        robot.init();

        ITDAutonomousActionExecutor.AutonomousParameters parameters = new ITDAutonomousActionExecutor.AutonomousParameters(robot, followerManager, scheduler, intakeFourbar, depositionArm, telemetry);

        actions = new ITDAutonomousActionExecutor(parameters) {
            @Override
            public void buildActions() {
                ArrayList<AutonomousEnumeratedAction> actions = new ArrayList<>();

                actions.add(generateInitialPreloadDeposit());
                actions.add(generateFirstPreloadDepo());
                actions.add(generateSecondPreloadDepo());
                actions.add(generateThirdSampleDepo());
                actions.add(generateSubmersibleIntake());
                actions.add(generateSubCycleDepo());
                actions.add(generateSubmersibleIntake());
                actions.add(generateSubCycleDepo());
                actions.add(generateSubmersibleIntake());
                actions.add(generateSubCycleDepo());
                actions.add(generateSubmersibleIntake());
                actions.add(generateSubCycleDepo());
                actions.add(generateSubmersibleIntake());

                this.actions = actions;
            }
        };
    }

    @Override
    public void RevAmpedLoop() {
        if (actions.update()) {
            setNextState();
        }
    }

    @Override
    public void update() {
        telemetry.update();
        robot.update();
        followerManager.update();
    }

    @Override
    public void RevAmpedStart() {
        setAutoState(0);
        AutonomousActionExecuter.overallTimer.reset();
    }

    @Override
    public void RevAmpedStop() {
        limelight.pause();
        AutoTeleopCommunication.setStartPose(follower.getPose());
        scheduler.clear();
        robot.close();
    }

    private void setAutoState(int autoState) {
        scheduler.clear();
        followerManager.followPath(autoState);
        actions.setAutoState(autoState);
    }

    private void setNextState() {
        setAutoState(AutonomousActionExecuter.getAutoState());
    }
}