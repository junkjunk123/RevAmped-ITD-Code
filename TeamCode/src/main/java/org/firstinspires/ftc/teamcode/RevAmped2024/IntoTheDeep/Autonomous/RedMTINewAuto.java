package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import static org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.Actions.ITDAutonomousMethods.generateFirstPreloadDepo;
import static org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.Actions.ITDAutonomousMethods.generateInitialPreloadDeposit;
import static org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.Actions.ITDAutonomousMethods.generateSecondPreloadDepo;
import static org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.Actions.ITDAutonomousMethods.generateSubCycleDepo;
import static org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.Actions.ITDAutonomousMethods.generateSubmersibleIntake;
import static org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.Actions.ITDAutonomousMethods.generateThirdSampleDepo;
import static org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.Paths.SampleAutoPaths.startPose;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.Paths.SampleAutoPaths;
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
                pathChains = SampleAutoPaths.buildPaths(follower);
            }

            @Override
            public void setStartingPose() {
                follower.setStartingPose(startPose);
            }
        };

        robot.init();

        ITDAutonomousActionExecutor.AutonomousParameters parameters = new ITDAutonomousActionExecutor.AutonomousParameters(robot, followerManager, scheduler, intakeFourbar, depositionArm, telemetry);

        actions = new ITDAutonomousActionExecutor(parameters) {
            @Override
            public void buildActions() {
                actions = Arrays.asList(generateInitialPreloadDeposit(), generateFirstPreloadDepo(), generateSecondPreloadDepo(), generateThirdSampleDepo(),
                        generateSubmersibleIntake(), generateSubCycleDepo(), generateSubmersibleIntake(), generateSubCycleDepo(),
                        generateSubmersibleIntake(), generateSubCycleDepo(), generateSubmersibleIntake(), generateSubCycleDepo(), generateSubmersibleIntake());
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