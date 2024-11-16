package org.firstinspires.ftc.teamcode.RevAmped2024.Autonomous.IntoTheDeep;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierCurve;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;
import org.opencv.core.Mat;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.ITDMechanisms.Intake.ITDColorSensor;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.components.ITDMechanisms.RobotRevampedITDAuto;
import revAmped.purepursuit.util.Range;

@Autonomous(name = "RedLM1ITDFarSideAuto",group = "Game")
@Disabled
public class RedLM1ITDFarSideAuto extends LinearOpMode {
    private RobotRevampedITD robot;
    private Follower follower;

    ElapsedTime overallTimer = new ElapsedTime();
    ElapsedTime waitTimer1 = new ElapsedTime();

    private DelayManager delays;

    private enum AutoState {
        START,
        SAMPLE_1_INTAKE,
        SAMPLE_1_DEPO,
        SAMPLE_2_INTAKE,
        SAMPLE_2_DEPO,
        SAMPLE_3_INTAKE,
        SAMPLE_3_DEPO,
        PARK
    }

    AutoState currentState = AutoState.START;

    Pose startPose = new Pose(144-8,144-54,Math.PI), sample1 = new Pose(144-12,144-24,Math.PI),
            sample2 = new Pose(144-12,144-13,Math.PI), sample3 = new Pose(144-12, 144-9.5, Math.toRadians(170)), park = new Pose (144-60, 144-13, Math.PI);
    PathChain SAMPLE_1_INTAKE, SAMPLE_2_INTAKE, SAMPLE_3_INTAKE, Park;

    public void buildPaths() {
        SAMPLE_1_INTAKE = follower.pathBuilder()
                .addPath(new BezierLine(new Point(startPose), new Point(sample1)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .build();
        SAMPLE_2_INTAKE = follower.pathBuilder()
                .addPath(new BezierLine(new Point(sample1), new Point(sample2)))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .build();
        SAMPLE_3_INTAKE = follower.pathBuilder()
                .addPath(new BezierLine(new Point(sample2), new Point(sample3)))
                .setConstantHeadingInterpolation(sample3.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        Park = follower.pathBuilder()
                .addPath(new BezierLine(new Point(sample3), new Point(park)))
                .setConstantHeadingInterpolation(0)
                .build();
    }

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Red);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Red);
        follower = new Follower(hardwareMap);
        delays = new DelayManager();
        buildPaths();

        robot.setBulkReadManual();
        follower.setStartingPose(startPose);
        follower.setMaxPower(1);
        follower.followPath(SAMPLE_1_INTAKE);

        waitForStart();

        while (opModeIsActive()) {
            robot.update();
            delays.update();
            follower.update();

            switch (currentState) {
                case START:
                    if (!robot.hSwitch.isTouch()) {
                        robot.hslides.retract();
                        delays.add(new Delay(robot.hSwitch::isTouch, () -> {
                            robot.hslides.stop();
                            robot.hslides.resetPosition();
                        }));
                        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_COLLECT);
                    }

                    currentState = AutoState.SAMPLE_1_INTAKE;

                    break;
                case SAMPLE_1_INTAKE:
                    if (!follower.isBusy()) {
                        intake();
                    }

                    if (robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None) {
                        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
                        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_UP);
                        robot.intake.setPowerFaster(1f);
                        robot.hslides.retract();
                        delays.add(new Delay(robot.hSwitch::isTouch, () -> {
                            robot.hslides.resetPosition();
                            robot.hslides.stop();
                            robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_REST);
                            robot.depoTilt.setPositionFaster(ITDConstants.DEPO_TILT_REST);
                            robot.VH_MGN.setPositionFaster(ITDConstants.VH_MGN_REST);
                            robot.VHSlide.setPositionFaster(ITDConstants.VH_SLIDE_REST);
                            robot.intake.setPowerFaster(0f);
                            delays.add(new Delay(250, () -> {
                                robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_LOOSE_CLOSED);
                            }));
                            delays.add(new Delay(100, () -> {currentState = AutoState.SAMPLE_1_DEPO;}));
                        }));
                    }

                    break;
                case SAMPLE_1_DEPO:
                    if (!follower.isBusy()) {
                        robot.vslides.runToPosition(ITDConstants.VSLIDE_MIN + 50);
                        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, () -> {
                            robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_WING_DROPOFF);
                            robot.VH_MGN.setPositionFaster(ITDConstants.VH_MGN_SPECIMEN_INTAKE);
                            delays.add(new Delay(200, () -> {
                                robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
                                delays.add(new Delay(200, () -> {
                                    collapse();
                                    delays.add(new Delay(200, () -> robot.vslides.retract(() -> delays.add(new Delay(250, () -> {
                                        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_COLLECT);
                                        follower.followPath(SAMPLE_2_INTAKE);
                                        currentState = AutoState.SAMPLE_2_INTAKE;
                                    })))));
                                }));

                            }));
                        }));
                    }

                    break;
                case SAMPLE_2_INTAKE:
                    if (!follower.isBusy()) {
                        intake();
                    }

                    if (robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None) {
                        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
                        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_UP);
                        robot.intake.setPowerFaster(1f);
                        robot.hslides.retract();
                        delays.add(new Delay(robot.hSwitch::isTouch, () -> {
                            robot.hslides.resetPosition();
                            robot.hslides.stop();
                            robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_REST);
                            robot.depoTilt.setPositionFaster(ITDConstants.DEPO_TILT_REST);
                            robot.VH_MGN.setPositionFaster(ITDConstants.VH_MGN_REST);
                            robot.VHSlide.setPositionFaster(ITDConstants.VH_SLIDE_REST);
                            robot.intake.setPowerFaster(0f);
                            delays.add(new Delay(250, () -> {
                                robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_LOOSE_CLOSED);
                            }));
                            delays.add(new Delay(100, () -> currentState = AutoState.SAMPLE_2_DEPO));
                        }));
                    }

                    break;
                case SAMPLE_2_DEPO:
                    if (!follower.isBusy()) {
                        robot.vslides.runToPosition(ITDConstants.VSLIDE_MIN + 50);
                        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, () -> {
                            robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_WING_DROPOFF);
                            robot.VH_MGN.setPositionFaster(ITDConstants.VH_MGN_SPECIMEN_INTAKE);
                            delays.add(new Delay(200, () -> {
                                robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
                                delays.add(new Delay(200, () -> {
                                    collapse();
                                    delays.add(new Delay(200, () -> robot.vslides.retract(() -> delays.add(new Delay(250, () -> {
                                        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_COLLECT);
                                        follower.followPath(SAMPLE_3_INTAKE);
                                        currentState = AutoState.SAMPLE_3_INTAKE;
                                    })))));
                                }));

                            }));
                        }));
                    }

                    break;
                case SAMPLE_3_INTAKE:
                    if (!follower.isBusy()) {
                        intake();
                    }

                    if (robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None) {
                        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
                        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_UP);
                        robot.intake.setPowerFaster(1f);
                        robot.hslides.retract();
                        delays.add(new Delay(robot.hSwitch::isTouch, () -> {
                            robot.hslides.resetPosition();
                            robot.hslides.stop();
                            robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_REST);
                            robot.depoTilt.setPositionFaster(ITDConstants.DEPO_TILT_REST);
                            robot.VH_MGN.setPositionFaster(ITDConstants.VH_MGN_REST);
                            robot.VHSlide.setPositionFaster(ITDConstants.VH_SLIDE_REST);
                            robot.intake.setPowerFaster(0f);
                            delays.add(new Delay(250, () -> {
                                robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_LOOSE_CLOSED);
                            }));
                            delays.add(new Delay(100, () -> currentState = AutoState.SAMPLE_3_DEPO));
                        }));
                    }

                    break;
                case SAMPLE_3_DEPO:
                    if (!follower.isBusy()) {
                        robot.vslides.runToPosition(ITDConstants.VSLIDE_MIN + 50);
                        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, () -> {
                            robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_WING_DROPOFF);
                            robot.VH_MGN.setPositionFaster(ITDConstants.VH_MGN_SPECIMEN_INTAKE);
                            delays.add(new Delay(200, () -> {
                                robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
                                delays.add(new Delay(200, () -> {
                                    collapse();
                                    delays.add(new Delay(200, () -> robot.vslides.retract(() -> delays.add(new Delay(250, () -> {
                                        follower.followPath(Park);
                                        currentState = AutoState.PARK;
                                    })))));
                                }));

                            }));
                        }));
                    }

                    break;
                case PARK:
                    robot.prepareForTeleOp(follower.getPose());
            }
        }
    }

    private void intake() {
        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_UP);
        robot.hslideLock.setPosition(ITDConstants.HSLIDE_LOCK_UP);
        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
        delays.add(new Delay(200, () -> robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX)));
        robot.colorSensor.setRunning(true);
        delays.add(new Delay(500, () -> robot.hslideLock.setPositionFaster(ITDConstants.HSLIDE_LOCK_DOWN)));
        robot.intake.setPower(1f);
    }

    private void collapse() {
        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_CLOSED);
        robot.depoWrist.setPositionFaster(ITDConstants.DEPO_WRIST_REST);
        robot.depoTilt.setPositionFaster(ITDConstants.DEPO_TILT_NEUTRAL);
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_NEUTRAL);
        robot.VH_MGN.setPositionFaster(ITDConstants.VH_MGN_NEUTRAL);
        robot.VHSlide.setPositionFaster(ITDConstants.VH_SLIDE_NEUTRAL);
        robot.VHSlide.setPositionFaster(ITDConstants.VH_SLIDE_REST);
        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_UP);
    }
}