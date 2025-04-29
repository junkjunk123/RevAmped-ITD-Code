package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDWebcamNew;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AutoTeleopCommunication;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDRevAmpedOpMode;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

public class RedMTIAuto extends ITDRevAmpedOpMode {
    private RobotRevampedITD robot;
    private DepositionArm depositionArm;
    private IntakeFourbar intakeFourbar;
    private Follower follower;
    private ITDWebcamNew limelight;
    private SampleAutonomousActions pathActions;
    private FollowerManager followerManager;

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
        pathActions = new SampleAutonomousActions(robot, follower, scheduler, intakeFourbar, depositionArm, limelight);
        robot.init();
        followerManager = new FollowerManager(follower);
    }

    @Override
    public void RevAmpedLoop() {

    }

    @Override
    public void update() {
        robot.update();
        followerManager.update();
        pathActions.update();
    }

    @Override
    public void RevAmpedStart() {
        followerManager.followPath(SampleAutonomousActions.AutoState.DEPOSIT_PRELOAD);
    }

    @Override
    public void RevAmpedStop() {
        limelight.pause();
        AutoTeleopCommunication.setStartPose(follower.getPose());
        scheduler.clear();
        robot.close();
    }
}
