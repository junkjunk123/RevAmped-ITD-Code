package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFlipperServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;

@Config
@Autonomous(name = "RedSampleAuto",group = "Game")
public class RedSampleAuto extends OpMode {
    @Config
    public static class RedSampleAutoCoordinates {
        //RedSampleAuto
        public static double startPoseX = 137.55, startPoseY = 66, startHeading = Math.PI;
        public static double initialSpecimenScoreX = 108, initialSpecimenScoreY = 66, initialSpecimenScoreHeading = Math.PI;

    }

    private Follower follower;
    private DelayManager delays;
    private int pathState = 0;
    private PathChain presetScore;
    private RobotRevampedITD robot;
    public static Pose startPose = new Pose(RedSampleAutoCoordinates.startPoseX, RedSampleAutoCoordinates.startPoseY, RedSampleAutoCoordinates.startHeading);
    public static Pose initialSpecimenScore = new Pose(RedSampleAutoCoordinates.initialSpecimenScoreX, RedSampleAutoCoordinates.initialSpecimenScoreY, RedSampleAutoCoordinates.initialSpecimenScoreHeading);

    @Override
    public void init() {
        robot.update();
        follower = new Follower(hardwareMap);
        delays = new DelayManager();
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Red, follower);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Red);

        buildPaths();
        follower.setStartingPose(startPose);
    }

    @Override
    public void init_loop() {
        follower.followPath(presetScore, true);
    }

    @Override
    public void loop() {
        follower.update();
        delays.update();
        autonomousPathUpdate();
    }

    @Override
    public void stop() {
        AllianceColorInstance.setStartPose(follower.getPose());
        delays.clear();
    }

    public void buildPaths() {
        presetScore = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(startPose), new Point(initialSpecimenScore))))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(1)
                .build();
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                rungDeposition();

                if (!follower.isBusy()) {
                    robot.depoClaw.open();
                    delays.add(new Delay(100, () -> {pathState = 1; robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL); delays.add(new Delay(200, this::collapseFromRungDeposit));}));
                }

                break;
            case 1:
        }
    }

    public void rungDeposition() {
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO);
        robot.vslides.runToPosition(200);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, 156/255f);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, 168/255f);
    }

    public void collapseFromRungDeposit() {
        robot.vslides.retract();
        robot.depoClaw.close();
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
    }
}
