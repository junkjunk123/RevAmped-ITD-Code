package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDRevAmpedOpMode;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

@Autonomous(name = "ClipVelTest", group = "Test")
public class ClipVelTest extends ITDRevAmpedOpMode {
    private RobotRevampedITD robot;
    private Follower follower;
    private DepositionArm depositionArm;
    private final Pose startPose = new Pose(6.45, 66, 0);
    private final Pose initialSpecimenDepositPose = new Pose(40.5, 72, Math.toRadians(0));
    private double initialVelocity = 0;
    private double finalVelocity = 0;
    private PathChain presetScore;
    private boolean clipped = true;

    @Override
    public void RevAmpedInit() {
        robot = new RobotRevampedITD(this);
        follower = new Follower(hardwareMap, FConstants.class, LConstants.class);
        depositionArm = new DepositionArm(robot, scheduler.delays, false);
        follower.setStartingPose(startPose);

        presetScore = follower.pathBuilder()
                .addPath(new BezierLine(startPose, initialSpecimenDepositPose))
                .setConstantHeadingInterpolation(0)
                .setNoDeceleration()
                .setPathEndTimeoutConstraint(0)
                .build();
    }

    @Override
    public void RevAmpedLoop() {
        if (follower.getVelocity().getMagnitude() < FollowerConstants.pathEndVelocityConstraint && new Point(follower.getPose()).distanceFrom(follower.getCurrentPath().getLastControlPoint()) < 4 && clipped) {
            clipped = false;
            robot.depoClaw.open();
            robot.VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);
            initialVelocity = follower.getVelocity().getXComponent();
            follower.breakFollowing();
        }
    }

    @Override
    public void update() {
        robot.update();
        follower.update();
        telemetry.addData("initialVelocity",initialVelocity);
        telemetry.addData("currentVelocity",follower.getVelocity().getXComponent());
        telemetry.update();
    }

    @Override
    public void RevAmpedStart() {
        follower.followPath(presetScore, true);
        robot.depoClaw.looseClose();
        robot.vslides.runToPosition(ITDConstants.VSLIDE_SPECIMEN_HIGH_RUNG);
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO_STRAIGHT_CLIP);
        depositionArm.specimenDepositStraightClipAuto();
    }

    @Override
    public RobotRevampedITD.OpModeType getOpModeType() {
        return RobotRevampedITD.OpModeType.SPECIMEN_AUTO;
    }
}
