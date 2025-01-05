package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import static org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.BlueSampleAuto.BlueSampleAutoCoordinates.slidePos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFlipperServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierPoint;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;
import org.firstinspires.ftc.teamcode.pedroPathing.tuning.FollowerConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;

@Autonomous(name = "BlueSpecimenAuto",group = "Game")
public class BlueSpecimenAuto extends OpMode {
    private RobotRevampedITD robot;
    private Follower follower;
    private DelayManager delays;
    private int pathState = 0;
    private boolean firstTime = true;
    private boolean firstTime1 = true;
    private Pose startPose = new Pose(6.45, 66, 0);
    private Pose initialSpecimenDepositPose = new Pose(32, 70, 0);
    private Pose firstSampleIntakePose = new Pose(25.9,47,Math.toRadians(-53));
    private Pose depositFirstSamplePose = new Pose(25, 43, Math.toRadians(-139));
    private Pose intakeSecondSamplePose = new Pose(25.9, 35, Math.toRadians(-43));
    private Pose depositSecondSamplePose = new Pose(25.9, 35, Math.toRadians(-140));
    private Pose intakeThirdSamplePose = new Pose(25.9, 24, Math.toRadians(-47));
    private Pose depositThirdSamplePose = new Pose(21.2, 25.9, Math.toRadians(0));
    //private Pose intakeFirstSpecimenPose = new Pose(11.5,35,Math.toRadians(0));
    private Pose firstSpecimenDepositPose = new Pose(26, 65, 0);
    private PathChain presetScore, firstSampleIntake, firstSampleDeposit, secondSampleIntake, secondSampleDeposit, thirdSampleIntake, thirdSampleDepo, firstScore, intakeFirstSpecimen;
    private ElapsedTime intakeTimer = new ElapsedTime();

    @Override
    public void init() {
        follower = new Follower(hardwareMap);
        delays = new DelayManager();
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Blue, follower);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Blue);

        robot.vslides.resetPosition();
        robot.hslides.resetPosition();

        buildPaths();
        follower.setStartingPose(startPose);

        robot.vslides.vslideInit();
        robot.hslides.hslideInit();

        FollowerConstants.pathEndTValueConstraint = 0.994;
    }

    private void buildPaths() {
        presetScore = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(startPose), new Point(initialSpecimenDepositPose))))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(2)
                .setPathEndTValueConstraint(0.8)
                .build();
        firstSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(initialSpecimenDepositPose),new Point(firstSampleIntakePose))))
                .setConstantHeadingInterpolation(firstSampleIntakePose.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        firstSampleDeposit = follower.pathBuilder()
                .addPath(new BezierLine(new Point(firstSampleIntakePose), new Point(depositFirstSamplePose)))
                .setConstantHeadingInterpolation(depositFirstSamplePose.getHeading())
                .setPathEndHeadingConstraint(0.017)
                .setPathEndHeadingConstraint(0)
                .build();
        secondSampleIntake = follower.pathBuilder()
                .addPath(new BezierPoint(new Point(intakeSecondSamplePose)))
                .setConstantHeadingInterpolation(intakeSecondSamplePose.getHeading())
                .setPathEndHeadingConstraint(0)
                .build();
        secondSampleDeposit = follower.pathBuilder()
                .addPath(new BezierPoint(new Point(depositSecondSamplePose)))
                .setConstantHeadingInterpolation(depositSecondSamplePose.getHeading())
                .setPathEndHeadingConstraint(0.017)
                .setPathEndHeadingConstraint(0)
                .build();
        thirdSampleIntake = follower.pathBuilder()
                .addPath(new BezierPoint(new Point(intakeThirdSamplePose)))
                .setConstantHeadingInterpolation(intakeThirdSamplePose.getHeading())
                .setPathEndHeadingConstraint(0)
                .build();
        thirdSampleDepo = follower.pathBuilder()
                .addPath(new BezierPoint(new Point(depositThirdSamplePose)))
                .setConstantHeadingInterpolation(depositThirdSamplePose.getHeading())
                .setPathEndHeadingConstraint(0)
                .build();
        firstScore = follower.pathBuilder()
                .addPath(new BezierLine(new Point(depositThirdSamplePose), new Point(firstSpecimenDepositPose)))
                .build();
    }

    public void init_loop() {
        follower.followPath(presetScore, true);
        firstTime = true;
    }
    @Override
    public void loop() {
        robot.update();
        follower.update();
        delays.update();
        autonomousPathUpdate();

        telemetry.addData("headingError",follower.getHeadingError());
        telemetry.addData("t",follower.getCurrentTValue());
        telemetry.addData("translational",follower.getTranslationalError());
        telemetry.addData("vel",follower.getDriveVelocityError());
        telemetry.update();
    }

    @Override
    public void stop() {
        AllianceColorInstance.setStartPose(follower.getPose());
        delays.clear();
    }

    private void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                if (firstTime1) {
                    robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP);
                    robot.vslides.runToPosition(RedSampleAuto.RedSampleAutoCoordinates.slidePos);
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
                    robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
                    robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, ITDConstants.AUTO_RUNG_ARM_FINAL);
                    robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.AUTO_RUNG_TILT_FINAL);
                    firstTime1 = false;
                }

                if (pathJustComplete()) {
                    robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.AUTO_RUNG_TILT_INITIAL);
                    robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO, ITDConstants.VHSLIDE_AUTO_RUNG_DEPO);
                    robot.vslides.runToPosition(200);
                    delays.add(new Delay(300, () -> {robot.depoClaw.open();}));
                    delays.add(new Delay(300, () -> {
                        nextState(firstSampleIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
                        delays.add(new Delay(200, this::collapseFromRungDeposit));
                    }));
                }

                break;
            case 1:
                follower.setMaxPower(0.8);

                if (pathJustComplete()) {
                    intakeSample(350);
                    intakeTimer.reset();
                }

                if (firstTime1 && ((robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && robot.getCycleState() == RobotRevampedITD.CycleState.SAMPLE_INTAKE) || (intakeTimer.milliseconds() > 4000 && !firstTime))) {
                    nextState(firstSampleDeposit);
                    delays.add(new Delay(200, () -> {robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX); intakeTimer.reset();}));
                    firstTime1 = false;
                    robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
                }

                break;
            case 2:
                if (pathJustComplete()) {
                    robot.intake.setPower(0);
                    robot.intakeTrapdoor.dropSample(delays);
                    delays.add(new Delay(200, () -> {nextState(secondSampleIntake); robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);}));
                    delays.add(new Delay(100, () -> robot.hslides.runToPosition(325)));
                    firstTime = false;
                    robot.intake.setPower(1f);
                }

                break;
            case 3:
                if (follower.atParametricEnd()) {
                    intakeTimer.reset();
                }

                if (firstTime1 && ((robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && robot.getCycleState() == RobotRevampedITD.CycleState.SAMPLE_INTAKE) || (intakeTimer.milliseconds() > 4000 && !firstTime))) {
                    nextState(secondSampleDeposit);
                    delays.add(new Delay(200, () -> {robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX); intakeTimer.reset();}));
                    firstTime1 = false;
                    robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
                }

                break;
            case 4:
                if (pathJustComplete()) {
                    firstTime = false;
                    robot.intake.setPower(0);
                    robot.intakeTrapdoor.dropSample(delays);
                    robot.hslides.runToPosition(250);
                    delays.add(new Delay(200, () -> {nextState(thirdSampleIntake); robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);}));
                    robot.intake.setPower(1f);
                }

                break;
            case 5:
                if (follower.atParametricEnd()) {
                    intakeTimer.reset();
                }

                if (firstTime1 && ((robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && robot.getCycleState() == RobotRevampedITD.CycleState.SAMPLE_INTAKE) || (intakeTimer.milliseconds() > 4000 && !firstTime))) {
                    transfer(() -> nextState(thirdSampleDepo));
                    firstTime1 = false;
                }

                break;
            case 6:
                if (firstTime1) {
                    giveToHumanPlayer();
                    firstTime1 = false;
                }

                if (pathJustComplete() && !firstTime1) {
                    delays.add(new Delay(600, () -> intakeSpecimen(() -> delays.add(new Delay(300, () -> {nextState(firstScore); robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER, ITDConstants.WRIST_DOWN_CLIP_POSITION);})))));
                }

                break;
            case 7:
                if (firstTime1) {
                    prepareForRungDepo();
                    firstTime1 = false;
                }

                if (pathJustComplete() && !firstTime1) {
                    robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.AUTO_RUNG_TILT_INITIAL);
                    robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO, ITDConstants.VHSLIDE_AUTO_RUNG_DEPO);
                    robot.vslides.runToPosition(200);
                    delays.add(new Delay(300, () -> {robot.depoClaw.open();}));
                    delays.add(new Delay(300, () -> {
                        nextState(firstSampleIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
                        delays.add(new Delay(200, this::collapseFromRungDeposit));
                    }));
                }

                break;
        }
    }

    private void prepareForRungDepo() {
        robot.vslides.runToPosition(slidePos);
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.DOWN_CLIP);
        delays.add(new Delay(500, () -> {robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP); rungDeposition();}));
    }

    private void rungDeposition() {
        robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, ITDConstants.AUTO_RUNG_ARM_FINAL);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.AUTO_RUNG_TILT_FINAL);
    }

    private void collapseFromRungDeposit() {
        robot.vslides.retract();
        robot.depoClaw.close();
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
    }

    private void nextState(PathChain pathChain) {
        firstTime1 = true;
        follower.followPath(pathChain, true);
        pathState++;
        firstTime = true;
    }

    private void nextState(PathChain pathChain, double power) {
        firstTime1 = true;
        follower.followPath(pathChain, true, power);
        pathState++;
        firstTime = true;
    }

    private void nextState(boolean resetFirstTime) {
        firstTime1 = true;
        pathState++;

        if (resetFirstTime) {
            firstTime = true;
        }
    }

    private boolean pathJustComplete() {
        boolean result = !follower.isBusy() && firstTime;

        if (result) {
            firstTime = false;
        }

        return result;
    }
    private boolean pathJustCompleteHeadingOnly() {
        boolean result = (follower.getHeadingError() <= follower.getCurrentPath().getPathEndHeadingConstraint()) && firstTime;

        if (result) {
            firstTime = false;
        }

        return result;
    }


    private void intakeSample() {
        delays.add(new Delay(100, () -> robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX, delays, robot.depoClaw)));
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
        robot.intake.setPower(1f);

        delays.add(new Delay(300, () -> robot.depoClaw.close()));
    }

    private void intakeSample(int extension) {
        robot.intakeTrapdoor.close();
        delays.add(new Delay(100, () -> robot.hslides.runToPosition(extension, delays, robot.depoClaw)));
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
        robot.intake.setPower(1f);

        delays.add(new Delay(300, () -> robot.depoClaw.close()));
    }

    private void transfer(Runnable action) {
        robot.depoClaw.open();
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
        delays.add(new Delay(200,() -> robot.hslides.retract(() -> {
            delays.add(new Delay(250, () -> robot.intake.setPower(0f)));
            delays.add(new Delay(500, () -> {
                robot.depoClaw.looseClose();
                robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                action.run();
            }));
        })));
    }

    public void giveToHumanPlayer(Runnable action) {
        robot.depoClaw.setCurrentState(DepoClawServo.ClawState.LOOSE_CLOSED, ITDConstants.DEPO_CLAW_SUPER_LOOSE);
        robot.setCycleState(RobotRevampedITD.CycleState.GIVE_TO_HUMAN_PLAYER);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.GIVE_TO_HUMAN_PLAYER);
        delays.add(new Delay(500, () -> {robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.GIVE_TO_HUMAN_PLAYER); robot.depoClaw.open(); action.run();}));
        robot.VHSlide.setCurrentState(VHSlides.MGNState.GIVE_TO_HUMAN_PLAYER);
    }

    public void giveToHumanPlayer() {
        robot.depoClaw.setCurrentState(DepoClawServo.ClawState.LOOSE_CLOSED, ITDConstants.DEPO_CLAW_SUPER_LOOSE);
        robot.setCycleState(RobotRevampedITD.CycleState.GIVE_TO_HUMAN_PLAYER);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.GIVE_TO_HUMAN_PLAYER);
        delays.add(new Delay(900, () -> {robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.GIVE_TO_HUMAN_PLAYER); robot.depoClaw.open();}));
        robot.VHSlide.setCurrentState(VHSlides.MGNState.GIVE_TO_HUMAN_PLAYER);
    }

    public void intakeSpecimen(Runnable action) {
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_INTAKE);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
        robot.setSpecimen(true);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
        robot.vslides.retract();

        delays.add(new Delay(300, () -> {robot.depoClaw.close(); action.run();}));
    }
}
