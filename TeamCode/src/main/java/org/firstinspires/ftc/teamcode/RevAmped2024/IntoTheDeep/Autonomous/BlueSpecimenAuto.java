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

import java.util.concurrent.atomic.AtomicBoolean;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.purepursuit.util.Range;

@Autonomous(name = "BlueSpecimenAuto",group = "Game")
public class BlueSpecimenAuto extends OpMode {
    private RobotRevampedITD robot;
    private Follower follower;
    private DelayManager delays;
    private int pathState = 0;
    private boolean firstTime = true;
    private boolean firstTime1 = true;
    private boolean firstTime2 = false;
    private Pose startPose = new Pose(6.45, 66, 0);
    private Pose initialSpecimenDepositPose = new Pose(32, 70, 0);
    private Pose firstSampleIntakePose = new Pose(22, 13, 0);
    private Pose secondSampleIntakePose = new Pose(22, 22.5,0);
    private Pose specimenIntakePose = new Pose(12.5,35.5,0);
    private Pose firstSpecimenDepositPose = new Pose(26, 68, 0);
    private Pose secondSpecimenDepositPose = new Pose(26,66,0);
    private Pose thirdSpecimenDepositPose = new Pose(26, 64, 0);
    private PathChain presetScore, firstSampleIntake, firstSpecimenDeposit, secondSampleIntake, firstSpecimenIntake, secondSpecimenIntake, secondSpecimenDeposit, thirdSpecimenIntake, thirdSpecimenDeposit;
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
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(50)
                .build();
        secondSampleIntake = follower.pathBuilder()
                .addPath(new BezierLine(new Point(firstSampleIntakePose), new Point(secondSampleIntakePose)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(50)
                .build();
        firstSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierLine(new Point(secondSampleIntakePose),new Point(specimenIntakePose)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(50)
                .build();
        firstSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierLine(new Point(specimenIntakePose), new Point(firstSpecimenDepositPose)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(2)
                .setPathEndTValueConstraint(0.8)
                .build();
        secondSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierLine(new Point(firstSpecimenDepositPose), new Point(specimenIntakePose)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(50)
                .build();
        secondSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierLine(new Point(specimenIntakePose), new Point(secondSpecimenDepositPose)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(2)
                .setPathEndTValueConstraint(0.8)
                .build();
        thirdSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierLine(new Point(secondSpecimenDepositPose), new Point(specimenIntakePose)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(50)
                .build();
        thirdSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierLine(new Point(specimenIntakePose), new Point(thirdSpecimenDepositPose)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(2)
                .setPathEndTValueConstraint(0.8)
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
    }

    @Override
    public void stop() {
        AllianceColorInstance.setStartPose(follower.getPose());
        delays.clear();
    }

    private void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                if (firstTime) {
                    rungDeposition();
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
                if (pathJustComplete() && !(robot.getCycleState() == RobotRevampedITD.CycleState.HIGH_BASKET_DEPO)) {
                    robot.intake.setPower(1f);
                    robot.hslides.runToPosition(robot.hslides.getTargetPosition() + 80);
                    robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                    intakeTimer.reset();
                }

                if (firstTime1 && ((robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && robot.getCycleState() == RobotRevampedITD.CycleState.SAMPLE_INTAKE) || (intakeTimer.milliseconds() > 4000 && !firstTime))) {
                    transfer(() -> delays.add(new Delay(200, () -> {giveToHumanPlayer(() -> {
                        giveToHumanPlayerToNeutral();
                        nextState(secondSampleIntake);
                    });})));
                    firstTime1 = false;
                }

                break;
            case 2:
                if (pathJustComplete() && !(robot.getCycleState() == RobotRevampedITD.CycleState.HIGH_BASKET_DEPO)) {
                    robot.intake.setPower(1f);
                    robot.hslides.runToPosition(robot.hslides.getTargetPosition() + 80);
                    robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                    intakeTimer.reset();
                }

                if (firstTime1 && ((robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && robot.getCycleState() == RobotRevampedITD.CycleState.SAMPLE_INTAKE) || (intakeTimer.milliseconds() > 4000 && !firstTime))) {
                    transfer(() -> delays.add(new Delay(200, () -> {giveToHumanPlayer(() -> {nextState(firstSpecimenIntake); robot.depoClaw.open();});})));
                    firstTime1 = false;
                }

                break;
            case 3:
                if (pathJustComplete()) {
                    delays.add(new Delay(500, () -> {
                        robot.depoClaw.close();
                        delays.add(new Delay(200, () -> {
                            rungDepositionDownClip();
                            nextState(firstSpecimenDeposit);
                        }));
                    }));
                }

                break;
            case 4:
                if (pathJustComplete()) {
                    robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.AUTO_RUNG_TILT_INITIAL);
                    robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO, ITDConstants.VHSLIDE_AUTO_RUNG_DEPO);
                    robot.vslides.runToPosition(200);
                    delays.add(new Delay(300, () -> {robot.depoClaw.open();}));
                    delays.add(new Delay(300, () -> {
                        nextState(secondSpecimenIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
                        delays.add(new Delay(200, () -> {intakeSpecimenFromRungDeposit(); nextState(secondSpecimenIntake);}));
                    }));
                }

                break;
            case 5:
                if (pathJustComplete()) {
                    delays.add(new Delay(500, () -> {
                        robot.depoClaw.close();
                        delays.add(new Delay(200, () -> {
                            rungDepositionDownClip();
                            nextState(secondSpecimenDeposit);
                        }));
                    }));
                }

                break;
            case 6:
                if (pathJustComplete()) {
                    robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.AUTO_RUNG_TILT_INITIAL);
                    robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO, ITDConstants.VHSLIDE_AUTO_RUNG_DEPO);
                    robot.vslides.runToPosition(200);
                    delays.add(new Delay(300, () -> {robot.depoClaw.open();}));
                    delays.add(new Delay(300, () -> {
                        nextState(secondSpecimenIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
                        delays.add(new Delay(200, () -> {intakeSpecimenFromRungDeposit(); nextState(thirdSpecimenIntake);}));
                    }));
                }

                break;
            case 7:
                if (pathJustComplete()) {
                    delays.add(new Delay(500, () -> {
                        robot.depoClaw.close();
                        delays.add(new Delay(200, () -> {
                            rungDepositionDownClip();
                            nextState(thirdSpecimenDeposit);
                        }));
                    }));
                }

                break;
            case 8:
                if (pathJustComplete()) {
                    robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.AUTO_RUNG_TILT_INITIAL);
                    robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO, ITDConstants.VHSLIDE_AUTO_RUNG_DEPO);
                    robot.vslides.runToPosition(200);
                    delays.add(new Delay(300, () -> {robot.depoClaw.open();}));
                    delays.add(new Delay(300, () -> {
                        nextState(secondSpecimenIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
                        delays.add(new Delay(200, this::collapseFromRungDeposit));
                    }));
                }
        }
    }

    private void extendFurther() {
        int currentPos = robot.hslides.getCurrentPosition();
        currentPos = Range.clip(currentPos + 50, ITDConstants.HSLIDES_MAX - 200, ITDConstants.HSLIDES_MAX);
        robot.hslides.runToPosition(currentPos);
    }

    private void intakeSample() {
        robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX, delays);
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
        robot.intake.setPower(1f);
    }

    private void intakeSampleLess() {
        robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX-100, delays);
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
        //robot.intake.setPower(1f);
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
            delays.add(new Delay(100, () -> robot.intake.setPower(0f)));
            delays.add(new Delay(250, () -> {
                robot.depoClaw.looseClose();
                robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                action.run();
            }));
        })));
    }

    private void transfer(Runnable action, PathChain turnFirst) {
        follower.followPath(turnFirst, true);
        AtomicBoolean run = new AtomicBoolean(false);
        delays.add(new Delay(750, () -> run.set(true)));
        delays.add(new Delay(() -> !follower.isBusy() || run.get(), () -> {
            robot.depoClaw.open();
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
            robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
            robot.depoArm.setCurrentState(DepoArmServo.ArmState.TRANSFER);
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
            robot.VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);
            robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
            delays.add(new Delay(200,() -> robot.hslides.retract(() -> {
                delays.add(new Delay(100, () -> robot.intake.setPower(0f)));
                delays.add(new Delay(250, () -> {
                    robot.depoClaw.looseClose();
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    action.run();
                }));
            })));
        }));
    }

    private void highBasketDeposition(Runnable action, int cycle) {
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
        robot.vslides.runToPosition(ITDConstants.VSLIDE_HIGH_BASKET);
        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN - 100, () -> {
            robot.depoClaw.close();
            robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET);
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_BASKET, ITDConstants.DEPO_TILT_BASKET_AUTO);
            robot.VHSlide.setCurrentState(VHSlides.MGNState.BASKET_DEPO);
            delays.add(new Delay(() -> Math.abs(robot.vslides.getAveragedPosition() - ITDConstants.VSLIDE_HIGH_BASKET) < 25, () -> {
                delays.add(new Delay(100, () -> robot.depoWrist.setCurrentState(DepoWristServo.WristState.BASKET)));
                if (cycle == 1) {
                    delays.add(new Delay(300, () -> {
                        robot.depoClaw.open();
                        delays.add(new Delay(100, action));
                    }));
                } else if (cycle == 2) {
                    delays.add(new Delay(400, () -> {
                        robot.depoClaw.open();
                        delays.add(new Delay(100, action));
                    }));
                } else if (cycle == 3 || cycle == 4) {
                    delays.add(new Delay(450, () -> {
                        robot.depoClaw.open();
                        delays.add(new Delay(100, action));
                    }));
                }
            }));
        }));
    }

    private void retract() {
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.depoClaw.close();

        delays.add(new Delay(180, () -> {
            robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
            robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
            delays.add(new Delay(200, () -> robot.vslides.retract()));
            if (!(robot.intakeFlipper.getCurrentState() == IntakeFlipperServo.IntakeFlipperState.INTAKE)) {
                robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
            } else {
                robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
            }
        }));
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

    private void rungDeposition() {
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP);
        robot.vslides.runToPosition(RedSampleAuto.RedSampleAutoCoordinates.slidePos);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, ITDConstants.AUTO_RUNG_ARM_FINAL);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.AUTO_RUNG_TILT_FINAL);
    }

    private void rungDepositionDownClip() {
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP);
        robot.vslides.runToPosition(RedSampleAuto.RedSampleAutoCoordinates.slidePos);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.DOWN_CLIP);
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
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
        robot.vslides.retract();
        delays.add(new Delay(300, () -> {robot.depoClaw.close(); action.run();}));
    }

    public void intakeSpecimenFromRungDeposit() {
        robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
        delays.add(new Delay(300, () -> {
            robot.depoClaw.close();
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
            delays.add(new Delay(250, () -> {robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.SPECIMEN_INTAKE); robot.depoClaw.open();}));
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
            robot.depoArm.setCurrentState(DepoArmServo.ArmState.SPECIMEN_INTAKE);
            robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
            robot.vslides.retract(() -> robot.depoClaw.open());
        }));
    }

    public void giveToHumanPlayerToNeutral() {
        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
        robot.intakeTrapdoor.close();
        robot.depoClaw.close();
        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
    }
}
