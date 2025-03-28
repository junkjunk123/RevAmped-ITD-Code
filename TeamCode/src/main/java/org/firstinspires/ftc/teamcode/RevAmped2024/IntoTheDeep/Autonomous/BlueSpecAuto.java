package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.MathFunctions;
import com.pedropathing.pathgen.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTurretServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.Scheduler;

@Config
@Autonomous(name = "BlueSpecAuto", group = "Game")
public class BlueSpecAuto extends OpMode {
    private Scheduler scheduler;
    private RobotRevampedITD robot;
    private Follower follower;
    private DepositionArm depositionArm;
    private IntakeFourbar intakeFourbar;
    private final ElapsedTime intakeTimer = new ElapsedTime();
    private int pathState = 0;
    private boolean firstTime = true;
    private boolean firstTime1 = true;
    private boolean firstTime2 = false;
    private boolean autisticSampleScore = false;
    private final Pose startPose = new Pose(6.45, 66, 0);
    private final Pose initialSpecimenDepositPose = pose(30, 72, Math.toRadians(300));
    private final Pose firstSampleIntakePose = pose(0,0,Math.toRadians(315));
    private final Pose secondSampleIntakePose = pose(0,0,Math.toRadians(315));
    private final Pose thirdSampleIntakePose = pose(0,0,Math.toRadians(315));
    private final Pose intakeSpecPose = pose(6.25,78.25,Math.toRadians(45));
    private final Pose scoreControlPose1 = pose(20,41, Math.toRadians(45));
    private final Pose scoreControlPose2 = pose(28,64,Math.toRadians(45));
    private final Pose scorePose1 = pose(36.5,60,Math.toRadians(45));
    private final Pose scorePose2 = pose(36.5,62,Math.toRadians(45));
    private final Pose scorePose3 = pose(36.5,64,Math.toRadians(45));
    private final Pose scorePose4 = pose(36.5,66,Math.toRadians(45));
    private final Pose scorePose5 = pose(36.5,68,Math.toRadians(45));
    private final Pose scoreSampleAutisticPose = pose(26,131,Math.toRadians(0)); //Tangential
    private final Pose scoreSamplePose = pose(10,128.5,Math.toRadians(270));
    private ElapsedTime elapsedTime = new ElapsedTime();
    private PathChain presetScore, firstSampleIntake, firstSpecimenDeposit, secondSampleIntake, firstSpecimenIntake, secondSpecimenIntake, secondSpecimenDeposit, thirdSpecimenIntake, thirdSpecimenDeposit, thirdSampleIntake, fourthSpecimenIntake, fourthSpecimenDeposit, intakeSample, scoreSample, firstSampleDropToHumanPlayer, secondSampleDropToHumanPlayer, thirdSampleDropToHumanPlayer;

    public Pose pose(double x, double y, double heading) {
        Pose temp = new Pose(x, y, heading);
        return MathFunctions.subtractPoses(temp, startPose);
    }

    public Pose convertBack(Pose pose) {
        return MathFunctions.addPoses(pose, startPose);
    }

    @Override
    public void init() {
        scheduler = new Scheduler();
        robot = new RobotRevampedITD(this, RobotRevampedITD.OpModeType.SAMPLE_AUTO, RobotRevampedITD.AllianceColor.Blue, startPose, scheduler.delays);
        follower = new Follower(hardwareMap, FConstants.class, LConstants.class);
        depositionArm = new DepositionArm(robot, scheduler.delays, false);
        depositionArm.setUseGyro(false);
        intakeFourbar = new IntakeFourbar(robot, scheduler.delays);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Blue);
        buildPaths();
        follower.setStartingPose(new Pose());
        //follower.setStartingPose(startPose);
        robot.init();
    }

    @Override
    public void init_loop() {
        follower.followPath(presetScore, true);
    }

    @Override
    public void loop() {
        robot.update();
        follower.update();
        scheduler.update();
        autonomousPathUpdate();
    }

    public void start() {
        robot.depoClaw.looseClose();
        robot.vslides.runToPosition(ITDConstants.VSLIDE_DOWN_CLIP);
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP);
        depositionArm.specimenDepositDownClipAuto();
        elapsedTime.reset();
    }

    private void buildPaths() {
        presetScore = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(), initialSpecimenDepositPose))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .build();
        firstSampleIntake = follower.pathBuilder()
                .addPath(new BezierLine(initialSpecimenDepositPose, firstSampleIntakePose))
                .setConstantHeadingInterpolation(firstSampleIntakePose.getHeading())
                .setPathEndTimeoutConstraint(100)
                .build();
        firstSampleDropToHumanPlayer = follower.pathBuilder()
                .addPath(new BezierPoint(firstSampleIntakePose))
                .setConstantHeadingInterpolation(Math.toRadians(225))
                .setPathEndTimeoutConstraint(0)
                .build();
        secondSampleIntake = follower.pathBuilder()
                .addPath(new BezierLine(firstSampleIntakePose, secondSampleIntakePose))
                .setConstantHeadingInterpolation(secondSampleIntakePose.getHeading())
                .setPathEndTimeoutConstraint(100)
                .build();
        secondSampleDropToHumanPlayer = follower.pathBuilder()
                .addPath(new BezierPoint(secondSampleIntakePose))
                .setConstantHeadingInterpolation(Math.toRadians(225))
                .setPathEndTimeoutConstraint(0)
                .build();
        thirdSampleIntake = follower.pathBuilder()
                .addPath(new BezierLine(secondSampleIntakePose, thirdSampleIntakePose))
                .setConstantHeadingInterpolation(thirdSampleIntakePose.getHeading())
                .setPathEndTimeoutConstraint(100)
                .build();
        thirdSampleDropToHumanPlayer = follower.pathBuilder()
                .addPath(new BezierPoint(thirdSampleIntakePose))
                .setConstantHeadingInterpolation(Math.toRadians(225))
                .setPathEndTimeoutConstraint(100)
                .build();
        firstSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierLine(thirdSampleIntakePose, intakeSpecPose))
                .setLinearHeadingInterpolation(Math.toRadians(225), Math.toRadians(45))
                .setPathEndTimeoutConstraint(100)
                .build();
        firstSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, scorePose1))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(0)
                .build();
        secondSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose1, scoreControlPose2, scoreControlPose1, intakeSpecPose))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(100)
                .build();
        secondSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, scorePose2))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(0)
                .build();
        thirdSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose2, scoreControlPose2, scoreControlPose1, intakeSpecPose))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(100)
                .build();
        thirdSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, scorePose3))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(0)
                .build();
        fourthSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose3, scoreControlPose2, scoreControlPose1, intakeSpecPose))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(100)
                .build();
        fourthSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, scorePose4))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(100)
                .build();
        intakeSample = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose4, scoreControlPose2, scoreControlPose1, intakeSpecPose))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(100)
                .build();

        if (autisticSampleScore) {
            scoreSample = follower.pathBuilder()
                    .addPath(new BezierLine(intakeSpecPose, scoreSampleAutisticPose))
                    .setTangentHeadingInterpolation()
                    .setPathEndTimeoutConstraint(100)
                    .addParametricCallback(0.5, () -> {
                        robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
                        depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET_2, () -> firstTime1 = false);
                        robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    })
                    .build();
        } else {
            scoreSample = follower.pathBuilder()
                    .addPath(new BezierLine(intakeSpecPose, scoreSampleAutisticPose))
                    .setReversed(true)
                    .setPathEndTimeoutConstraint(100)
                    .addParametricCallback(0.5, () -> {
                        robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
                        depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET_2, () -> firstTime1 = false);
                        robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    })
                    .build();
        }
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                if (pathJustComplete()) {
                    clipSpec(() -> scheduler.add(new Delay(300, () -> {robot.depoClaw.open(); nextState(firstSampleIntake); collapseFromRung();})));
                }

                break;
            case 1:
                if (pathJustComplete()) {
                    intakeSample(ITDConstants.HSLIDES_MAX);
                    Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() == robot.allianceColorToDetectionColor(), () -> nextState(firstSampleDropToHumanPlayer));
                    colorSensorDelay.setCancelation(2000, () -> scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> nextState(secondSampleIntake, 3))));
                    scheduler.add(colorSensorDelay);
                }

                break;
            case 2:
                if (pathJustComplete()) {
                    outtake();
                    Runnable nextState = () -> nextState(secondSampleIntake);
                    scheduler.add(new Delay(() -> robot.colorSensor.getColor() == ITDColorSensor.DetectionColor.None, nextState).setCancelation(1500, nextState));
                }

                break;
            case 3:
                if (pathJustComplete()) {
                    intakeSample(ITDConstants.HSLIDES_MAX);
                    Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() == robot.allianceColorToDetectionColor(), () -> nextState(secondSampleDropToHumanPlayer));
                    colorSensorDelay.setCancelation(2000, () -> scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> nextState(thirdSampleIntake, 5))));
                    scheduler.add(colorSensorDelay);
                }

                break;
            case 4:
                if (pathJustComplete()) {
                    outtake();
                    Runnable nextState = () -> nextState(thirdSampleIntake);
                    scheduler.add(new Delay(() -> robot.colorSensor.getColor() == ITDColorSensor.DetectionColor.None, nextState).setCancelation(1500, nextState));
                }

                break;
            case 5:
                if (pathJustComplete()) {
                    intakeSample(ITDConstants.HSLIDES_MAX);
                    Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() == robot.allianceColorToDetectionColor(), () -> nextState(thirdSampleDropToHumanPlayer));
                    colorSensorDelay.setCancelation(2000, () -> scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> nextState(firstSpecimenIntake, 5))));
                    scheduler.add(colorSensorDelay);
                }

                break;
            case 6:
                if (pathJustComplete()) {
                    outtake();
                    Runnable nextState = () -> {nextState(firstSpecimenIntake); intakeFourbar.transfer(); robot.hslides.retract();};
                    scheduler.add(new Delay(() -> robot.colorSensor.getColor() == ITDColorSensor.DetectionColor.None, nextState).setCancelation(1500, nextState));
                }

                break;
            case 7:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(500, () -> grabIntoSpecDepo(() -> {nextState(firstSpecimenDeposit);})));
                }

                break;
            case 8:
                if (pathJustComplete()) {
                    clipSpec(() -> scheduler.add(new Delay(300, () -> {robot.depoClaw.open(); nextState(secondSpecimenIntake); collapseFromRung();})));
                }

                break;
            case 9:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(500, () -> grabIntoSpecDepo(() -> nextState(secondSpecimenDeposit))));
                }

                break;
            case 10:
                if (pathJustComplete()) {
                    clipSpec(() -> scheduler.add(new Delay(300, () -> {robot.depoClaw.open(); nextState(thirdSpecimenIntake); collapseFromRung();})));
                }

                break;
            case 11:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(500, () -> grabIntoSpecDepo(() -> nextState(thirdSpecimenDeposit))));
                }

                break;
            case 12:
                if (pathJustComplete()) {
                    clipSpec(() -> scheduler.add(new Delay(300, () -> {robot.depoClaw.open(); nextState(fourthSpecimenIntake); collapseFromRung();})));
                }

                break;
            case 13:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(500, () -> grabIntoSpecDepo(() -> nextState(fourthSpecimenDeposit))));
                }

                break;
            case 14:
                if (pathJustComplete()) {
                    clipSpec(() -> scheduler.add(new Delay(300, () -> {robot.depoClaw.open(); nextState(intakeSample); collapseFromRung();})));
                }

                break;
            case 15:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(500, () -> grabIntoSpecDepo(() -> nextState(scoreSample))));
                }

                break;
            case 16:
                if (pathJustComplete()) {
                    dropInBasket();
                    scheduler.add(new Delay(150, () -> {
                        nextState();
                        robot.vslides.retract();
                        depositionArm.resetDepoArm();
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

    public void outtake() {
        intakeFourbar.middlePosition();
        robot.intakeTrapdoor.spitSample(robot.intake);
    }

    public void specIntakeFromNeutral() {
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_INTAKE);
        intakeFourbar.middlePosition();
        scheduler.add(new Delay(200, () -> depositionArm.specimenIntakeAuto(true)));
    }

    public void specIntakeFromRungDepo() {
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_INTAKE);
        intakeFourbar.middlePosition();
        scheduler.add(new Delay(200, () -> depositionArm.specimenIntakeAuto(true, () -> robot.depoArm.reached(DepoArmServo.ArmVoltageState.AT_SPEC_INTAKE_FOR_TURRET), robot.vslides::retract)));
    }

    public void grabIntoSpecDepo(Runnable action) {
        robot.depoClaw.close();
        Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
            robot.vslides.runToPosition(ITDConstants.VSLIDE_DOWN_CLIP);
            robot.depoTilt.prepForSpecDepo();
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
            action.run();
            scheduler.delays.add(400, this::rungDepo);
        });
        clawDelay.setCancelation(500, robot.depoClaw::specimenIntake);
        scheduler.delays.add(clawDelay);
    }

    private void rungDepo() {
        robot.depoClaw.looseClose();
        robot.vslides.runToPosition(ITDConstants.VSLIDE_DOWN_CLIP);
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP);
        depositionArm.specimenDepositDownClip(true);
        robot.depoTurret.setCurrentState(DepoTurretServo.TurretState.AUTO_RUNG);
    }
}
