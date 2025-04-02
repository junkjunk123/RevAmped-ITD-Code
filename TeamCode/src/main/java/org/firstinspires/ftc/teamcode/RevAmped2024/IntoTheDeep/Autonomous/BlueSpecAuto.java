package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTurretServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDRevAmpedOpMode;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import revAmped.components.CommandScheduler.Delay;

@Config
@Autonomous(name = "BlueSpecAuto", group = "Game")
public class BlueSpecAuto extends ITDRevAmpedOpMode {
    private RobotRevampedITD robot;
    private Follower follower;
    private DepositionArm depositionArm;
    private IntakeFourbar intakeFourbar;
    private final ElapsedTime intakeTimer = new ElapsedTime();
    private int pathState = 0;
    private boolean firstTime = true;
    private boolean firstTime1 = true;
    private boolean firstTime2 = false;
    private final Pose startPose = new Pose(6.45, 66, 0);
    private final Pose initialSpecimenDepositPose = new Pose(37.5, 72, Math.toRadians(0));
    private final Pose firstSampleIntakePose = new Pose(24.5,45,Math.toRadians(310));
    private final Pose secondSampleIntakePose = new Pose(28.5,36,Math.toRadians(294));
    private final Pose thirdSampleIntakePose = new Pose(26.5,27,Math.toRadians(306));
    private final Pose intakeSpecPose = new Pose(11.75,42,Math.toRadians(30));
    private final Pose scoreControlPose1 = new Pose(20,41, Math.toRadians(30));
    private final Pose scoreControlPose2 = new Pose(28,64,Math.toRadians(30));
    private final Pose scorePose1 = new Pose(37.5,60,Math.toRadians(30));
    private final Pose scorePose2 = new Pose(37.5,60,Math.toRadians(30));
    private final Pose scorePose3 = new Pose(37.5,60,Math.toRadians(30));
    private final Pose scorePose4 = new Pose(37.5,60,Math.toRadians(30));
    private final Pose scorePose5 = new Pose(37.5,60,Math.toRadians(30));
    private ElapsedTime elapsedTime = new ElapsedTime();
    private PathChain presetScore, firstSampleIntake, firstSpecimenDeposit, secondSampleIntake, firstSpecimenIntake, secondSpecimenIntake, secondSpecimenDeposit, thirdSpecimenIntake, thirdSpecimenDeposit, thirdSampleIntake, fourthSpecimenIntake, fourthSpecimenDeposit, firstSampleDropToHumanPlayer, secondSampleDropToHumanPlayer, thirdSampleDropToHumanPlayer, fifthSpecimenIntake, fifthSpecimenDeposit, subDropToHumanPlayer;

    @Override
    public void RevAmpedInit() {
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Red, startPose);
        follower = new Follower(hardwareMap, FConstants.class, LConstants.class);
        depositionArm = new DepositionArm(robot, scheduler.delays, false);
        intakeFourbar = new IntakeFourbar(robot, scheduler.delays);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Red);
        buildPaths();
        follower.setStartingPose(startPose);
        robot.init();
    }

    @Override
    public void RevAmpedInitLoop() {
        follower.followPath(presetScore, true);
    }

    @Override
    public void update() {
        robot.update();
        follower.update();
        telemetry.addData("busy",follower.isBusy());
        telemetry.addData("headingError",follower.getHeadingError());
        telemetry.addData("pathState",pathState);
    }

    @Override
    public void RevAmpedLoop() {
        autonomousPathUpdate();
        telemetry.update();
    }

    public void RevAmpedStart() {
        robot.depoClaw.looseClose();
        robot.vslides.runToPosition(ITDConstants.VSLIDE_SPECIMEN_HIGH_RUNG);
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO_STRAIGHT_CLIP);
        depositionArm.specimenDepositStraightClipAuto();
        elapsedTime.reset();
    }

    private void buildPaths() {
        presetScore = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(), initialSpecimenDepositPose))
                .setConstantHeadingInterpolation(0)
                .setNoDeceleration()
                .setPathEndTimeoutConstraint(0)
                .addParametricCallback(0.9, () -> {
                    robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX/4);
                    scheduler.add(new Delay(200, () -> {
                        robot.intake.setPower(1f);
                        intakeFourbar.intake();
                        robot.hslides.runToPosition(hSlideMotor.MAX_ETENSION);
                        scheduler.add(new Delay(() -> robot.allianceColorToDetectionColor() == robot.colorSensor.getColor() && !firstTime1, () -> {
                            robot.hslides.retract(() -> nextState(subDropToHumanPlayer));
                            intakeFourbar.transfer();
                            robot.intake.setPower(0f);
                        }));
                    }));
                })
                .build();
        subDropToHumanPlayer = follower.pathBuilder()
                .addPath(new BezierLine(initialSpecimenDepositPose, firstSampleIntakePose))
                .setLinearHeadingInterpolation(firstSampleIntakePose.getHeading(), Math.toRadians(240))
                .addParametricCallback(0.75, () -> robot.hslides.runToPosition(hSlideMotor.MAX_ETENSION))
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .build();
        firstSampleIntake = follower.pathBuilder()
                .addPath(new BezierPoint(firstSampleIntakePose))
                .setConstantHeadingInterpolation(firstSampleIntakePose.getHeading())
                .setPathEndTimeoutConstraint(100)
                .build();
        firstSampleDropToHumanPlayer = follower.pathBuilder()
                .addPath(new BezierPoint(firstSampleIntakePose))
                .setConstantHeadingInterpolation(Math.toRadians(240))
                .setPathEndTimeoutConstraint(0)
                .setGlobalDeceleration()
                .build();
        secondSampleIntake = follower.pathBuilder()
                .addPath(new BezierLine(firstSampleIntakePose, secondSampleIntakePose))
                .setConstantHeadingInterpolation(secondSampleIntakePose.getHeading())
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .build();
        secondSampleDropToHumanPlayer = follower.pathBuilder()
                .addPath(new BezierPoint(secondSampleIntakePose))
                .setConstantHeadingInterpolation(Math.toRadians(235))
                .setPathEndTimeoutConstraint(0)
                .setGlobalDeceleration()
                .build();
        thirdSampleIntake = follower.pathBuilder()
                .addPath(new BezierLine(secondSampleIntakePose, thirdSampleIntakePose))
                .setConstantHeadingInterpolation(thirdSampleIntakePose.getHeading())
                .addParametricCallback(0.75, () -> {robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX); robot.intake.setPower(1f);})
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .build();
        thirdSampleDropToHumanPlayer = follower.pathBuilder()
                .addPath(new BezierPoint(thirdSampleIntakePose))
                .setConstantHeadingInterpolation(Math.toRadians(235))
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .build();
        firstSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierLine(new Point(thirdSampleIntakePose), new Point(intakeSpecPose.getX() + 10.5, intakeSpecPose.getY())))
                .setLinearHeadingInterpolation(Math.toRadians(240), Math.toRadians(45))
                .addPath(new BezierLine(new Point(intakeSpecPose.getX() + 10.5, intakeSpecPose.getY()), new Point(intakeSpecPose.getX() - 1.5, intakeSpecPose.getY())))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setGlobalDeceleration()
                .setPathEndTimeoutConstraint(100)
                .build();
        firstSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, scorePose1))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(0)
                .setNoDeceleration()
                .build();
        secondSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose1, scoreControlPose2, scoreControlPose1, new Pose(intakeSpecPose.getX() - 1, intakeSpecPose.getY(), intakeSpecPose.getHeading())))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .build();
        secondSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, scorePose2))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(0)
                .setNoDeceleration()
                .build();
        thirdSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose2, scoreControlPose2, scoreControlPose1, new Pose(intakeSpecPose.getX() - 0.5, intakeSpecPose.getY(), intakeSpecPose.getHeading())))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .build();
        thirdSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, scorePose3))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(0)
                .setNoDeceleration()
                .build();
        fourthSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose3, scoreControlPose2, scoreControlPose1, new Pose(intakeSpecPose.getX() - 1, intakeSpecPose.getY(), intakeSpecPose.getHeading())))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .build();
        fourthSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, scorePose4))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(0)
                .setNoDeceleration()
                .build();
        fifthSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose4, scoreControlPose2, scoreControlPose1, new Pose(intakeSpecPose.getX() - 0.5, intakeSpecPose.getY(), intakeSpecPose.getHeading())))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .build();
        fifthSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, scorePose5))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(0)
                .setNoDeceleration()
                .build();
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(300, () -> {
                        robot.depoClaw.open();
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
                        firstTime1 = false;
                        scheduler.add(new Delay(200, this::specIntakeFromRungDepo));
                    }));
                }

                break;
            case 1:
                if (pathJustComplete()) {
                    firstTime = false;
                    outtake();
                    Runnable nextState = () -> {follower.followPath(firstSampleIntake, true); robot.intake.setPower(0); firstTime1 = false; robot.hslides.retract();};
                    scheduler.add(new Delay(500, nextState).setCancelation(1500, nextState));
                }

                if (follower.getHeadingError() < 0.008 && !firstTime1 && firstTime2) {
                    firstTime2 = false;
                    intakeSample(ITDConstants.HSLIDES_MAX);
                    Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() == robot.allianceColorToDetectionColor(), () -> {nextState(firstSampleDropToHumanPlayer); intakeFourbar.middlePosition();});
                    colorSensorDelay.setCancelation(2000, () -> scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> nextState(secondSampleIntake, 3))));
                    scheduler.add(colorSensorDelay);
                }

                break;
            case 2:
                if (follower.getPose().getHeading() - firstSampleDropToHumanPlayer.getPath(0).getHeadingGoal(1) < 0.025 && firstTime) {
                    firstTime = false;
                    outtake();
                    Runnable nextState = () -> {nextState(secondSampleIntake); robot.intake.setPower(0); robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX/3*2);};
                    scheduler.add(new Delay(500, nextState).setCancelation(1500, nextState));
                }

                break;
            case 3:
                if (pathJustComplete()) {
                    intakeSample(ITDConstants.HSLIDES_MAX);
                    Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() == robot.allianceColorToDetectionColor(), () -> {nextState(secondSampleDropToHumanPlayer); intakeFourbar.middlePosition();});
                    colorSensorDelay.setCancelation(2000, () -> scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> nextState(thirdSampleIntake, 5))));
                    scheduler.add(colorSensorDelay);
                }

                break;
            case 4:
                if (follower.getPose().getHeading() - secondSampleDropToHumanPlayer.getPath(0).getHeadingGoal(1) < 0.025 && firstTime) {
                    firstTime = false;
                    outtake();
                    robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
                    Runnable nextState = () -> {nextState(thirdSampleIntake); robot.intake.setPower(0f); scheduler.add(new Delay(200, () -> intakeFourbar.intake()));};
                    scheduler.add(new Delay(500, nextState).setCancelation(1500, nextState));
                }

                break;
            case 5:
                if (pathJustComplete()) {
                    robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                    Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() == robot.allianceColorToDetectionColor(), () -> {nextState(thirdSampleDropToHumanPlayer); intakeFourbar.middlePosition(); robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX/2);});
                    colorSensorDelay.setCancelation(2000, () -> {scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> nextState(firstSpecimenIntake, 5))); telemetry.addData("failed","state");});
                    scheduler.add(colorSensorDelay);
                }

                break;
            case 6:
                if (follower.getPose().getHeading() - thirdSampleDropToHumanPlayer.getPath(0).getHeadingGoal(1) < 0.025 && firstTime) {
                    firstTime = false;
                    outtake();
                    Runnable nextState = () -> {nextState(firstSpecimenIntake); robot.intake.setPower(0f); intakeFourbar.transfer(); robot.hslides.retract();};
                    scheduler.add(new Delay(500, nextState).setCancelation(1500, nextState));
                }

                break;
            case 7:
                if (pathJustComplete()) {
                    grabIntoSpecDepo(() -> nextState(firstSpecimenDeposit));
                }

                break;
            case 8:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(150, () -> {
                        robot.depoClaw.open();
                        nextState(secondSpecimenIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
                        robot.depoTurret.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
                        scheduler.add(new Delay(200, this::specIntakeFromRungDepo));
                    }));
                }

                break;
            case 9:
                if (pathJustComplete()) {
                    grabIntoSpecDepo(() -> nextState(secondSpecimenDeposit));
                }

                break;
            case 10:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(150, () -> {
                        robot.depoClaw.open();
                        nextState(thirdSpecimenIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
                        robot.depoTurret.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
                        scheduler.add(new Delay(200, this::specIntakeFromRungDepo));
                    }));
                }

                break;
            case 11:
                if (pathJustComplete()) {
                    grabIntoSpecDepo(() -> nextState(thirdSpecimenDeposit));
                }

                break;
            case 12:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(150, () -> {
                        robot.depoClaw.open();
                        nextState(fourthSpecimenIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
                        robot.depoTurret.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
                        scheduler.add(new Delay(200, this::specIntakeFromRungDepo));
                    }));
                }

                break;
            case 13:
                if (pathJustComplete()) {
                    grabIntoSpecDepo(() -> nextState(fourthSpecimenDeposit));
                }

                break;
            case 14:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(150, () -> {
                        robot.depoClaw.open();
                        nextState(fifthSpecimenIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
                        robot.depoTurret.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
                        scheduler.add(new Delay(200, this::specIntakeFromRungDepo));
                    }));
                }

                break;
            case 15:
                if (pathJustComplete()) {
                    grabIntoSpecDepo(() -> nextState(fifthSpecimenDeposit));
                }

                break;
            case 16:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(150, () -> {
                        robot.depoClaw.open();
                        nextState();
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
                        robot.depoTurret.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
                        scheduler.add(new Delay(200, this::specIntakeFromRungDepo));
                    }));
                }

                break;
        }
    }

    private void nextState() {
        firstTime1 = true;
        pathState++;
        firstTime = true;
        firstTime2 = true;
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

    private boolean pathJustComplete() {
        boolean result = !follower.isBusy() && firstTime;

        if (result) {
            firstTime = false;
        }

        return result;
    }

    private void dropInBasket() {
        scheduler.add(new Delay(50, robot.depoClaw::open));
        robot.depoTilt.sampleDepoAutoDownFinal();
    }

    public void intakeSample(int pos) {
        intakeFourbar.intakePreloadAuto();
        robot.hslides.runToPositionAuto(pos, true);
        robot.intake.setPower(1f);
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
    }

    public void clipSpec(Runnable action) {
        depositionArm.clipSpec();
        scheduler.add(new Delay(250, () -> {robot.vslides.runToPosition(ITDConstants.VSLIDE_DOWN_CLIP_FINAL); action.run();}));
    }

    public void collapseFromRung() {
        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);

        robot.intakeTrapdoor.close();
        intakeFourbar.middlePosition();

        scheduler.delays.addOptionalDelay(robot.depoClaw.getCurrentState() != DepoClawServo.ClawState.CLOSED, new Delay(300, () -> {
            scheduler.delays.addOptionalDelay(robot.depoWrist.getCurrentState() == DepoWristServo.WristState.TRANSFER, new Delay(200, () -> {
                robot.depoClaw.close();
                depositionArm.resetDepoArm();
                robot.vslides.retract();
            }));
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        }));
        robot.depoClaw.open();
    }

    public void collapseFromRungFirst() {
        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
        robot.intakeTrapdoor.close();
        robot.depoClaw.close();
        depositionArm.resetDepoArm();
        robot.VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);
        scheduler.add(new Delay(500, () -> robot.vslides.retract()));
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
    }

    public void outtake() {
        intakeFourbar.middlePosition();
        robot.intakeTrapdoor.unlockSample();
        robot.intake.setPower(-1f);
    }

    public void specIntakeFromNeutral() {
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_INTAKE);
        intakeFourbar.middlePosition();
        scheduler.add(new Delay(200, () -> depositionArm.specimenIntakeAuto(true)));
    }

    public void specIntakeFromRungDepo() {
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_INTAKE);
        //intakeFourbar.middlePosition();
        scheduler.add(new Delay(200, () -> depositionArm.specimenIntakeAuto(true, () -> robot.depoArm.reached(DepoArmServo.ArmVoltageState.AT_SPEC_INTAKE_FOR_TURRET), robot.vslides::retract)));
    }

    public void grabIntoSpecDepo(Runnable action) {
        robot.depoClaw.close();
        scheduler.add(new Delay(robot.depoClaw::hasSample, () -> {
            robot.vslides.runToPosition(ITDConstants.VSLIDE_SPECIMEN_HIGH_RUNG);
            depositionArm.specimenDepositStraightClipAutoTurret();
            action.run();
        }).setCancelation(500, () -> {
            robot.depoClaw.open();
            PathChain correction = follower.pathBuilder()
                    .addPath(new BezierLine(new Point(intakeSpecPose.getX() + 5, intakeSpecPose.getY()), new Point(intakeSpecPose)))
                    .setConstantHeadingInterpolation(0)
                    .build();
            follower.followPath(correction, true);
            scheduler.add(new Delay(follower::atParametricEnd, () -> grabIntoSpecDepoRetrial(action)));
        }));
    }

    public void grabIntoSpecDepoRetrial(Runnable action) {
        robot.depoClaw.close();
        scheduler.add(new Delay(300, () -> {
            robot.vslides.runToPosition(ITDConstants.VSLIDE_SPECIMEN_HIGH_RUNG);
            depositionArm.specimenDepositStraightClipAutoTurret();
            action.run();
        }));
    }

    private void rungDepo() {
        robot.depoClaw.looseClose();
        robot.vslides.runToPosition(ITDConstants.VSLIDE_DOWN_CLIP);
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP);
        depositionArm.specimenDepositDownClip(true);
        robot.depoTurret.setCurrentState(DepoTurretServo.TurretState.AUTO_RUNG);
    }

    @Override
    public RobotRevampedITD.OpModeType getOpModeType() {
        return RobotRevampedITD.OpModeType.SPECIMEN_AUTO;
    }
}
