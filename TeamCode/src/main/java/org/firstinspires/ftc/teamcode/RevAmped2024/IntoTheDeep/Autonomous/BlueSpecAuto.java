package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.MathFunctions;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.CommandScheduler.Scheduler;
import revAmped.util.Range;

@Disabled
@Config
@Autonomous(name = "BlueSpecimenAuto", group = "Game")
public class BlueSpecAuto extends OpMode {
    private RobotRevampedITD robot;
    private Follower follower;
    private Scheduler scheduler;
    private IntakeFourbar intakeFourbar;
    private DepositionArm depositionArm;
    private int pathState = 0;
    private boolean firstTime = true;
    private boolean firstTime1 = true;
    private boolean firstTime2 = false;
    private final Pose startPose = new Pose(6.45, 66, 0);
    private final Pose initialSpecimenDepositPose = pose(30, 72, 0);
    private final Pose secondSampleIntakePose = pose(21.75, 13, 0);
    private final Pose thirdSampleIntakePose = pose(21.75, 24, 0);
    private final Pose firstSampleIntakePose = pose(22, 13.5, Math.toRadians(-26));
    //private Pose firstSampleIntakePose = pose(22,10.5,Math.toRadians(-12));
    private final Pose specimenIntakePose = pose(11.65, 34.5, 0);
    private final Pose firstSpecimenDepositPose = pose(30, 70, 0);
    private final Pose secondSpecimenDepositPose = pose(30.5, 68, 0);
    private final Pose thirdSpecimenDepositPose = pose(30, 66, 0);
    private final Pose fourthSpecimenDepositPose = pose(28.75, 64, 0);
    private PathChain presetScore, firstSampleIntake, firstSpecimenDeposit, secondSampleIntake, firstSpecimenIntake, secondSpecimenIntake, secondSpecimenDeposit, thirdSpecimenIntake, thirdSpecimenDeposit, thirdSampleIntake, fourthSpecimenIntake, fourthSpecimenDeposit;
    private PathChain goBack1, goBack2, goBack3, scoreSampleWallSide, scoreSampleSubSide;
    private final ElapsedTime intakeTimer = new ElapsedTime();

    @Override
    public void init() {
        scheduler = new Scheduler();
        robot = new RobotRevampedITD(this, RobotRevampedITD.OpModeType.SAMPLE_AUTO, RobotRevampedITD.AllianceColor.Red, startPose, scheduler.delays);
        follower = new Follower(hardwareMap, FConstants.class, LConstants.class);
        depositionArm = new DepositionArm(robot, scheduler.delays, false);
        intakeFourbar = new IntakeFourbar(robot, scheduler.delays);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Red);
        buildPaths();
        follower.setStartingPose(new Pose());
        //follower.setStartingPose(startPose);
        robot.init();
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
                .addPath(new BezierLine(new Point(initialSpecimenDepositPose), new Point(firstSampleIntakePose)))
                .setConstantHeadingInterpolation(firstSampleIntakePose.getHeading())
                .setPathEndTimeoutConstraint(50)
                .build();
        goBack1 = follower.pathBuilder()
                .addPath(new BezierLine(new Point(firstSampleIntakePose), new Point(firstSampleIntakePose.getX() - 7, firstSampleIntakePose.getY(), 1)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .build();
        secondSampleIntake = follower.pathBuilder()
                .addPath(new BezierLine(new Point(firstSampleIntakePose.getX() - 10, firstSampleIntakePose.getY(), 1), new Point(secondSampleIntakePose)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(50)
                .build();
        goBack2 = follower.pathBuilder()
                .addPath(new BezierLine(new Point(secondSampleIntakePose), new Point(secondSampleIntakePose.getX() - 6, secondSampleIntakePose.getY(), 1)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .build();
        thirdSampleIntake = follower.pathBuilder()
                .addPath(new BezierLine(new Point(secondSampleIntakePose.getX() - 10, secondSampleIntakePose.getY(), 1), new Point(thirdSampleIntakePose)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(50)
                .build();
        goBack3 = follower.pathBuilder()
                .addPath(new BezierLine(new Point(thirdSampleIntakePose), new Point(thirdSampleIntakePose.getX() - 5, thirdSampleIntakePose.getY(), 1)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .build();
        firstSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierLine(new Point(thirdSampleIntakePose.getX() - 5, thirdSampleIntakePose.getY(), 1), new Point(specimenIntakePose)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(200)
                .build();
        firstSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(new Point(specimenIntakePose), new Point(firstSpecimenDepositPose.getX() - 15, firstSpecimenDepositPose.getY() - 5, 1), new Point(firstSpecimenDepositPose)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(2)
                .setPathEndTValueConstraint(0.8)
                .build();
        secondSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(new Point(firstSpecimenDepositPose), new Point(firstSpecimenDepositPose.getX() - 10, firstSpecimenDepositPose.getY(), 1), new Point(specimenIntakePose.getX() + 10, specimenIntakePose.getY(), 1), new Point(specimenIntakePose.getX(), specimenIntakePose.getY(), 1)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(200)
                .build();
        secondSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(new Point(specimenIntakePose), new Point(secondSpecimenDepositPose.getX() - 15, secondSpecimenDepositPose.getY() - 5, 1), new Point(secondSpecimenDepositPose)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(2)
                .setPathEndTValueConstraint(0.8)
                .build();
        thirdSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(new Point(secondSpecimenDepositPose), new Point(secondSpecimenDepositPose.getX() - 10, secondSpecimenDepositPose.getY(), 1), new Point(specimenIntakePose.getX() + 10, specimenIntakePose.getY(), 1), new Point(specimenIntakePose.getX(), specimenIntakePose.getY(), 1)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(200)
                .build();
        thirdSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(new Point(specimenIntakePose), new Point(thirdSpecimenDepositPose.getX() - 14, thirdSpecimenDepositPose.getY() - 5, 1), new Point(thirdSpecimenDepositPose)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(2)
                .setPathEndTValueConstraint(0.8)
                .build();
        fourthSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(new Point(thirdSpecimenDepositPose), new Point(thirdSpecimenDepositPose.getX() - 10, thirdSpecimenDepositPose.getY(), 1), new Point(specimenIntakePose.getX() + 10, specimenIntakePose.getY(), 1), new Point(specimenIntakePose.getX(), specimenIntakePose.getY(), 1)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(200)
                .build();
        fourthSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(new Point(specimenIntakePose), new Point(fourthSpecimenDepositPose.getX() - 15, fourthSpecimenDepositPose.getY(), 1), new Point(fourthSpecimenDepositPose)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(50)
                .build();
    }

    public void init_loop() {
        follower.followPath(presetScore, true);
        firstTime = true;
    }

    public void start() {
        follower.followPath(presetScore, true);
    }

    @Override
    public void loop() {
        robot.update();
        follower.update();
        scheduler.update();
        autonomousPathUpdate();
    }

    @Override
    public void stop() {
        AllianceColorInstance.setStartPose(follower.getPose());
        scheduler.clear();
        robot.close();
    }

    private void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                if (firstTime) {
                    rungDeposition();
                }

                if (pathJustComplete()) {
                    robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.DOWN_RUNG_TILT_INITIAL);
                    robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO, ITDConstants.VHSLIDE_FINAL_RUNG_DEPO);
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_DOWN_CLIP_FINAL);
                    scheduler.add(new Delay(300, () -> {
                        robot.depoClaw.open();
                        nextState(firstSampleIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
                        scheduler.add(new Delay(200, this::collapseFromRungDeposit));
                    }));
                }

                break;
            case 1:
                if (pathJustComplete() && !(robot.getCycleState() == RobotRevampedITD.CycleState.HIGH_BASKET_DEPO)) {
                    intakeSample();
                    intakeTimer.reset();
                }

                if (firstTime1 && ((robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && robot.getCycleState() == RobotRevampedITD.CycleState.SAMPLE_INTAKE) || (intakeTimer.milliseconds() > 4000 && !firstTime))) {
                    transfer(() -> scheduler.add(new Delay(200, () -> {
                        giveToHumanPlayer(() -> {
                            giveToHumanPlayerToNeutral();
                            intakeSample();
                            nextState(secondSampleIntake);
                        }, goBack1);
                    })));
                    firstTime1 = false;
                }

                break;
            case 2:
                if (pathJustComplete() && !(robot.getCycleState() == RobotRevampedITD.CycleState.HIGH_BASKET_DEPO)) {
                    intakeTimer.reset();
                }

                if (firstTime1 && ((robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && robot.getCycleState() == RobotRevampedITD.CycleState.SAMPLE_INTAKE) || (intakeTimer.milliseconds() > 4000 && !firstTime))) {
                    transfer(() -> scheduler.add(new Delay(200, () -> giveToHumanPlayer(() -> {
                        giveToHumanPlayerToNeutral();
                        intakeSampleLess();
                        nextState(thirdSampleIntake);
                    }, goBack2))));
                    firstTime1 = false;
                }

                break;
            case 3:
                if (pathJustComplete() && !(robot.getCycleState() == RobotRevampedITD.CycleState.HIGH_BASKET_DEPO)) {
                    intakeTimer.reset();
                    scheduler.add(new Delay(200, () -> robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX)));
                }

                if (firstTime1 && ((robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && robot.getCycleState() == RobotRevampedITD.CycleState.SAMPLE_INTAKE) || (intakeTimer.milliseconds() > 4000 && !firstTime))) {
                    transfer(() -> scheduler.add(new Delay(200, () -> giveToHumanPlayer(() -> {
                        nextState(firstSpecimenIntake);
                        robot.depoClaw.specimenIntake();
                    }, goBack3))));
                    firstTime1 = false;
                }

                break;
            case 4:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(500, () -> {
                        grabFromHumanPlayer();
                        scheduler.add(new Delay(500, () -> {
                            rungDepositionDownClip();
                            nextState(firstSpecimenDeposit);
                        }));
                    }));
                }

                break;
            case 5:
                if (pathJustComplete()) {
                    robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.DOWN_RUNG_TILT_INITIAL);
                    robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO, ITDConstants.VHSLIDE_FINAL_RUNG_DEPO);
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_DOWN_CLIP_FINAL);
                    scheduler.add(new Delay(300, () -> {
                        robot.depoClaw.open();
                        nextState(secondSpecimenIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
                        scheduler.add(new Delay(200, this::intakeSpecimenFromRungDeposit));
                    }));
                }

                break;
            case 6:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(500, () -> {
                        grabFromHumanPlayer();
                        scheduler.add(new Delay(500, () -> {
                            rungDepositionDownClip();
                            nextState(secondSpecimenDeposit);
                        }));
                    }));
                }

                break;
            case 7:
                if (pathJustComplete()) {
                    robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.DOWN_RUNG_TILT_INITIAL);
                    robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO, ITDConstants.VHSLIDE_FINAL_RUNG_DEPO);
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_DOWN_CLIP_FINAL);
                    scheduler.add(new Delay(300, () -> {
                        robot.depoClaw.open();
                    }));
                    scheduler.add(new Delay(300, () -> {
                        nextState(thirdSpecimenIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
                        scheduler.add(new Delay(200, this::intakeSpecimenFromRungDeposit));
                    }));
                }

                break;
            case 8:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(500, () -> {
                        grabFromHumanPlayer();
                        scheduler.add(new Delay(500, () -> {
                            rungDepositionDownClip();
                            nextState(thirdSpecimenDeposit);
                        }));
                    }));
                }

                break;
            case 9:
                if (pathJustComplete()) {
                    robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.DOWN_RUNG_TILT_INITIAL);
                    robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO, ITDConstants.VHSLIDE_FINAL_RUNG_DEPO);
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_DOWN_CLIP_FINAL);
                    scheduler.add(new Delay(300, () -> {
                        robot.depoClaw.open();
                        nextState(fourthSpecimenIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
                        scheduler.add(new Delay(200, this::intakeSpecimenFromRungDeposit));
                    }));
                }

                break;
            case 10:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(500, () -> {
                        grabFromHumanPlayer();
                        scheduler.add(new Delay(500, () -> {
                            rungDepositionDownClip();
                            nextState(fourthSpecimenDeposit);
                        }));
                    }));
                }

                break;
            case 11:
                if (pathJustComplete()) {
                    robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.DOWN_RUNG_TILT_INITIAL);
                    robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO, ITDConstants.VHSLIDE_FINAL_RUNG_DEPO);
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_DOWN_CLIP_FINAL);
                    scheduler.add(new Delay(300, () -> {
                        robot.depoClaw.open();
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
                        scheduler.add(new Delay(200, this::collapseFromRungDeposit));
                    }));
                }

                break;
        }
    }

    private void extendFurther() {
        int currentPos = robot.hslides.getCurrentPosition();
        currentPos = Range.clip(currentPos + 50, ITDConstants.HSLIDES_MAX - 200, ITDConstants.HSLIDES_MAX);
        robot.hslides.runToPosition(currentPos);
    }

    private void intakeSample() {
        robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.INTAKE);
        robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.INTAKE);
        robot.intake.setPower(1f);
    }

    private void intakeSampleLess() {
        robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX - 150);
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.INTAKE);
        robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.INTAKE);
        robot.intake.setPower(1f);
    }

    private void transfer(Runnable action) {
        robot.depoClaw.open();
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);
        robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
        robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.TRANSFER);
        scheduler.add(new Delay(150, () -> robot.hslides.retract(() -> {
            scheduler.add(new Delay(50, () -> robot.intake.setPower(0f)));
            scheduler.add(new Delay(200, () -> {
                robot.depoClaw.looseClose();
                robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                action.run();
            }));
        })));
    }

    private void nextState(PathChain pathChain) {
        firstTime1 = true;
        follower.followPath(pathChain, true);
        pathState++;
        firstTime = true;
        firstTime2 = true;
    }

    private void nextState(PathChain pathChain, int state) {
        firstTime1 = true;
        follower.followPath(pathChain, true);
        pathState = state;
        firstTime = true;
        firstTime2 = true;
    }

    private void nextState() {
        firstTime1 = true;
        pathState++;
        firstTime = true;
        firstTime2 = true;
    }

    private boolean pathJustComplete() {
        boolean result = !follower.isBusy() && firstTime;

        if (result) {
            firstTime = false;
        }

        return result;
    }

    private void grabFromHumanPlayer() {
        robot.depoClaw.close();
        scheduler.add(new Delay(300, () -> robot.vslides.runToPosition(150)));
    }

    private void rungDeposition() {
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP);
        robot.vslides.runToPosition(ITDConstants.VSLIDE_DOWN_CLIP);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, ITDConstants.DOWN_RUNG_ARM_FINAL);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.DOWN_RUNG_TILT_FINAL);
    }

    private void rungDepositionDownClip() {
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP);
        robot.vslides.runToPosition(ITDConstants.VSLIDE_DOWN_CLIP - 20);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.DOWN_CLIP);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, ITDConstants.DOWN_RUNG_ARM_FINAL);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.DOWN_RUNG_TILT_FINAL);
    }

    private void collapseFromRungDeposit() {
        robot.vslides.retract();
        robot.depoClaw.close();
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.INTAKE);
        robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.INTAKE);
    }

    public void giveToHumanPlayer(Runnable action, PathChain pathChain) {
        follower.followPath(pathChain, true);
        robot.depoClaw.superLooseClose();
        robot.setCycleState(RobotRevampedITD.CycleState.GIVE_TO_HUMAN_PLAYER);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.GIVE_TO_HUMAN_PLAYER);
        scheduler.add(new Delay(300, () -> {
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.GIVE_TO_HUMAN_PLAYER);
            scheduler.add(new Delay(300, () -> {
                robot.depoClaw.open();
            }));
            scheduler.add(new Delay(400, action));
        }));
        robot.VHSlide.setCurrentState(VHSlides.MGNState.GIVE_TO_HUMAN_PLAYER);
    }

    public void intakeSpecimenFromRungDeposit() {
        robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
        scheduler.add(new Delay(300, () -> {
            robot.depoClaw.close();
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
            scheduler.add(new Delay(250, () -> {
                robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.SPECIMEN_INTAKE);
                robot.depoClaw.specimenIntake();
            }));
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
            robot.depoArm.setCurrentState(DepoArmServo.ArmState.SPECIMEN_INTAKE);
            robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
            robot.vslides.retract(() -> robot.depoClaw.open());
        }));
    }

    public void giveToHumanPlayerToNeutral() {
        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
        robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.INTAKE);
        robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.INTAKE);
        robot.intakeTrapdoor.close();
        robot.depoClaw.close();
        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
    }

    public Pose pose(double x, double y, double heading) {
        Pose temp = new Pose(x, y, heading);
        return MathFunctions.subtractPoses(temp, startPose);
    }

    public Pose convertBack(Pose pose) {
        return MathFunctions.addPoses(pose, startPose);
    }
}
