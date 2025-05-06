package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import androidx.annotation.NonNull;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.MathFunctions;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.pedropathing.util.CustomPIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDWebcamNew;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import java.util.HashMap;
import java.util.Map;

import revAmped.components.PedroEnhancements.AutonomousEnumeratedAction;
import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.Scheduler;
import revAmped.util.Range;

public class SampleAutonomousActions {
    private final RobotRevampedITD robot;
    private final FollowerManagerSampleAuto followerManager;
    private final Follower follower;
    private final Scheduler scheduler;
    private final IntakeFourbar intakeFourbar;
    private final DepositionArm depositionArm;
    private final ITDWebcamNew limelight;
    private final CustomPIDFCoefficients translationalCoefficients = new CustomPIDFCoefficients(0.51, 0, 0.042, 0);
    private boolean driving = true;
    private boolean depo = true;
    private ElapsedTime overallTimer = new ElapsedTime();
    private HashMap<AutoState, AutonomousEnumeratedAction> actions = new HashMap<>();

    public enum AutoState {
        DEPOSIT_PRELOAD,
        DEPOSIT_FIRST_SAMPLE,
        DEPOSIT_SECOND_SAMPLE,
        DEPOSIT_THIRD_SAMPLE,
        INTAKE_FROM_SUB_1,
        DEPOSIT_FROM_SUB_1,
        INTAKE_FROM_SUB_2,
        DEPOSIT_FROM_SUB_2,
        INTAKE_FROM_SUB_3,
        DEPOSIT_FROM_SUB_3,
        INTAKE_FROM_SUB_4,
        DEPOSIT_FROM_SUB_4,
        PARK
    }
    private AutoState autoState = AutoState.DEPOSIT_PRELOAD;

    public SampleAutonomousActions(RobotRevampedITD robot, FollowerManagerSampleAuto follower, Scheduler scheduler, IntakeFourbar intakeFourbar, DepositionArm depositionArm, ITDWebcamNew limelight) {
        this.robot = robot;
        this.followerManager = follower;
        this.follower = follower.getFollower();
        this.scheduler = scheduler;
        this.intakeFourbar = intakeFourbar;
        this.depositionArm = depositionArm;
        this.limelight = limelight;

        actions.put(AutoState.DEPOSIT_PRELOAD, generateInitialPreloadDeposit());
        actions.put(AutoState.DEPOSIT_FIRST_SAMPLE, generateFirstPreloadDepo());
        actions.put(AutoState.DEPOSIT_SECOND_SAMPLE, generateSecondPreloadDepo());
        actions.put(AutoState.DEPOSIT_THIRD_SAMPLE, generateThirdSampleDepo());
        actions.put(AutoState.INTAKE_FROM_SUB_1, generateSubmersibleIntake(false));
        actions.put(AutoState.DEPOSIT_FROM_SUB_1, generateSubCycleDepo());
        actions.put(AutoState.INTAKE_FROM_SUB_2, generateSubmersibleIntake(true));
        actions.put(AutoState.DEPOSIT_FROM_SUB_2, generateSubCycleDepo());
        actions.put(AutoState.INTAKE_FROM_SUB_3, generateSubmersibleIntake(true));
        actions.put(AutoState.DEPOSIT_FROM_SUB_3, generateSubCycleDepo());
        actions.put(AutoState.INTAKE_FROM_SUB_4, generateSubmersibleIntake(true));
        actions.put(AutoState.DEPOSIT_FROM_SUB_4, generateSubCycleDepo());
        actions.put(AutoState.PARK, generateSubmersibleIntake(true));
    }

    public AutonomousEnumeratedAction generateSubmersibleIntake(boolean retract) {
        return new AutonomousEnumeratedAction() {
            private enum SubIntakeState {
                WAIT,
                DRIVING,
                FAILSAFE_INITIAL,
                FAILSAFE_UPDATE,
                RE_INTAKE,
                PARK,
                INTAKE;
            }
            private SubIntakeState subIntakeState = SubIntakeState.DRIVING;
            private ElapsedTime intakeTimer = new ElapsedTime();

            private boolean colorSensorEnabled = true;
            private PathChain pathChain;

            @Override
            protected void init() {
                if (retract) {
                    robot.vslides.startTransfer();
                    depositionArm.resetDepoArmAuto();
                }

                pathChain = followerManager.getPathChain(autoState);
                robot.intakeTrapdoor.close();
                robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
            }

            @Override
            protected void loop() {
                if (overallTimer.milliseconds() >= 28000 && subIntakeState != SubIntakeState.PARK) {
                    limelight.pause();

                    if (!driving) {
                        subIntakeState = SubIntakeState.PARK;
                        scheduler.add(new Delay(200, () -> robot.hslides.retract()));
                        intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.MIDDLE);
                        robot.vslides.runToPosition(182);
                        scheduler.delays.add(new Delay(() -> robot.vslides.getCurrentPosition() > 100, () -> {
                            robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, ITDConstants.DOWN_RUNG_ARM_FINAL);
                            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.DOWN_RUNG_TILT_FINAL);
                            robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
                            robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
                        }));
                    }
                }

                switch (subIntakeState) {
                    case DRIVING:
                        if (finishedDriving()) {
                            robot.depoClaw.open();
                            intakeFourbar.edgeSampleClearing();
                            robot.intake.setPower(-0.8f);
                            robot.hslides.runToPosition(hSlideMotor.MAX_ETENSION/8);

                            scheduler.add(new Delay(500, () -> {
                                intakeFourbar.intake();
                                robot.intake.setPower(1f);
                            }));

                            scheduler.add(new Delay(700, () -> {
                                robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
                                subIntakeState = SubIntakeState.INTAKE;
                                intakeTimer.reset();
                            }));
                        }

                        break;
                    case FAILSAFE_INITIAL:
                        intakeFourbar.transfer();
                        robot.intake.stop();
                        robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX/8);
                        follower.followPath(strafeFailsafe(), true);
                        subIntakeState = SubIntakeState.FAILSAFE_UPDATE;
                        break;
                    case FAILSAFE_UPDATE:
                        if (robot.hslides.getCurrentPosition() < ITDConstants.HSLIDES_MAX+5) {
                            subIntakeState = SubIntakeState.WAIT;
                            scheduler.add(new Delay(200, () -> subIntakeState = SubIntakeState.RE_INTAKE));
                        }

                        break;
                    case RE_INTAKE:
                        subIntakeState = SubIntakeState.WAIT;
                        intakeFourbar.intake();
                        robot.intake.setPower(1f);
                        scheduler.add(new Delay(200, () -> {
                            robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
                            subIntakeState = SubIntakeState.INTAKE;
                            intakeTimer.reset();
                        }));
                        break;
                    case INTAKE:
                        if (colorSensorEnabled) {
                            ITDColor.DetectionColor color = robot.colorSensor.getColor();

                            if (robot.correctColor(color)) {
                                colorSensorEnabled = false;
                                robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
                                completed = true;
                                subIntakeState = SubIntakeState.WAIT;
                            } else {
                                if (color != ITDColor.DetectionColor.None) {
                                    colorSensorEnabled = false;
                                    robot.hslides.setMult(0);
                                    robot.intakeTrapdoor.spitSample(robot.colorSensor, robot.intake, () -> {
                                        colorSensorEnabled = true;
                                        intakeFourbar.intakeAuto();
                                        scheduler.add(new Delay(200, () -> robot.hslides.setMult(1f)));
                                    }, true);
                                }
                            }

                            if (intakeTimer.milliseconds() > 2000) {
                                subIntakeState = SubIntakeState.FAILSAFE_INITIAL;
                            }
                        }


                        break;
                    case WAIT:
                        break;
                    case PARK:
                        break;
                }
            }

            @NonNull
            private Path strafeFailsafe() {
                Pose currentPos = follower.getPose();
                Path advance;

                if (pathChain.getPath(pathChain.size()).getLastControlPoint().getX() < 64) {
                    if (currentPos.getX() < 67) {
                        advance = new Path(new BezierPoint(new Point(Range.clip(currentPos.getX() + 3, 0, 69), currentPos.getY())));
                    } else {
                        advance = new Path(new BezierPoint(new Point(Range.clip(currentPos.getX() - 3, 0, 69), currentPos.getY())));
                    }
                } else {
                    if (currentPos.getX() < 60) {
                        advance = new Path(new BezierPoint(new Point(Range.clip(currentPos.getX() + 3, 0, 69), currentPos.getY())));
                    } else {
                        advance = new Path(new BezierPoint(new Point(Range.clip(currentPos.getX() - 3, 0, 69), currentPos.getY())));
                    }
                }
                advance.setConstantHeadingInterpolation(Math.toRadians(270));
                return advance;
            }

            @Override
            public boolean finishedDriving() {
                boolean result = ((follower.getHeadingError() < FollowerConstants.pathEndHeadingConstraint && follower.atParametricEnd() || (follower.getPose().getY() <= getLastPoint(pathChain).getY() && follower.getPose().getX() >= getLastPoint(pathChain).getX())) || (MathFunctions.distance(follower.getPose(), follower.getCurrentPath().getLastControlPoint()) < 4 && follower.getVelocity().getMagnitude() < FollowerConstants.pathEndVelocityConstraint)) && driving;

                if (result) {
                    driving = false;
                }

                return result;
            }
        };
    }

    public AutonomousEnumeratedAction generateInitialPreloadDeposit() {
        return new AutonomousEnumeratedAction() {
            private boolean depositionComplete = false;
            private boolean transfer = false;
            private boolean turretMovementComplete = false;

            @Override
            protected void init() {
                scheduler.delays.add(new Delay(450, () -> {
                    if (robot.hslides.getCurrentState() != hSlideMotor.HslideState.OUT) {
                        robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX / 2, false);
                    }

                    intakeFourbar.middlePosition();
                }));

                scheduler.add(new Delay(() -> follower.getCurrentTValue() >= 0.5, () -> robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO)));
                depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET_1, () -> turretMovementComplete = true);
                robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
            }

            @Override
            protected void loop() {
                if (driving) {
                    finishedDriving();
                } else {
                    if (!depositionComplete) {
                        if (turretMovementComplete && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 20 && turretMovementComplete) {
                            robot.depoClaw.open();
                            robot.depoTilt.sampleDepoAutoDownFinal();

                            scheduler.add(new Delay(450, () -> {
                                setDepositionComplete();
                                robot.vslides.startTransfer();
                                depositionArm.resetDepoArmAuto();
                            }));
                        }
                    } else if (transfer) {
                        transfer = false;
                        scheduler.add(new Delay(robot.depoClaw::hasSample, () -> completed = true));
                        //transfer
                    }
                }
            }

            @Override
            public boolean finishedDriving() {
                boolean result = !follower.isBusy() && driving;

                if (result) {
                    driving = false;
                }

                return result;
            }

            public void setDepositionComplete() {
                depositionComplete = true;
                intakeFourbar.intakePreloadAuto();
                robot.hslides.runToPositionAuto(hSlideMotor.MAX_ETENSION, false);
                robot.intake.setPower(1f);
                robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                scheduler.add(new Delay(() -> robot.colorSensor.getColor() == ITDColor.DetectionColor.Yellow, () -> transfer = true)
                        .setCancelation(2000, () -> {depo = false; completed = true;}));
            }
        };
    }

    public AutonomousEnumeratedAction generateFirstPreloadDepo() {
        return new AutonomousEnumeratedAction() {
            private boolean depositionComplete = !depo;
            private boolean transfer = false;
            private boolean turretMovementComplete = false;

            @Override
            protected void init() {
                if (!depositionComplete) {
                    scheduler.delays.add(new Delay(450, () -> {
                        if (robot.hslides.getCurrentState() != hSlideMotor.HslideState.OUT) {
                            robot.hslides.runToPositionAuto((ITDConstants.HSLIDES_MAX - 25) / 2, false);
                        }

                        intakeFourbar.middlePosition();
                    }));

                    robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
                    depositionArm.autoBasketDepo((ITDConstants.DEPO_TURRET_AUTO_BASKET + ITDConstants.DEPO_TURRET_AUTO_BASKET_2) / 2, () -> turretMovementComplete = true);
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                } else {
                    setDepositionComplete();
                }
            }

            @Override
            protected void loop() {
                if (driving) {
                    finishedDriving();
                } else {
                    if (!depositionComplete) {
                        if (turretMovementComplete && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 20 && turretMovementComplete) {
                            robot.depoClaw.open();
                            robot.depoTilt.sampleDepoAutoDownFinal();

                            scheduler.add(new Delay(450, () -> {
                                setDepositionComplete();
                                robot.vslides.startTransfer();
                                depositionArm.resetDepoArmAuto();
                            }));
                        }
                    } else if (transfer) {
                        transfer = false;
                        scheduler.add(new Delay(robot.depoClaw::hasSample, () -> completed = true));
                        //transfer
                    }
                }
            }

            @Override
            public boolean finishedDriving() {
                boolean result = !follower.isBusy() && driving;

                if (result) {
                    driving = false;
                }

                return result;
            }

            public void setDepositionComplete() {
                depositionComplete = true;
                intakeFourbar.intakePreloadAuto();
                robot.hslides.runToPositionAuto(hSlideMotor.MAX_ETENSION - 25, false);
                robot.intake.setPower(1f);
                robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                scheduler.add(new Delay(() -> robot.colorSensor.getColor() == ITDColor.DetectionColor.Yellow, () -> transfer = true)
                        .setCancelation(2000, () -> {depo = false; completed = true;}));
            }
        };
    }

    public AutonomousEnumeratedAction generateSecondPreloadDepo() {
        return new AutonomousEnumeratedAction() {
            private boolean depositionComplete = !depo;
            private boolean transfer = false;
            private boolean turretMovementComplete = false;

            @Override
            protected void init() {
                if (!depositionComplete) {
                    scheduler.delays.add(new Delay(200, () -> {
                        if (robot.hslides.getCurrentState() != hSlideMotor.HslideState.OUT) {
                            robot.hslides.runToPositionAuto((ITDConstants.HSLIDES_MAX - 25) / 2, false);
                        }

                        intakeFourbar.middlePosition();
                    }));

                    robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
                    depositionArm.autoBasketDepo((ITDConstants.DEPO_TURRET_AUTO_BASKET + ITDConstants.DEPO_TURRET_AUTO_BASKET_2) / 2, () -> turretMovementComplete = true);
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                } else {
                    setDepositionComplete();
                }
            }

            @Override
            protected void loop() {
                if (driving) {
                    finishedDriving();
                } else {
                    if (!depositionComplete) {
                        if (turretMovementComplete && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 20 && turretMovementComplete) {
                            robot.depoClaw.open();
                            robot.depoTilt.sampleDepoAutoDownFinal();

                            scheduler.add(new Delay(450, () -> {
                                setDepositionComplete();
                                robot.vslides.startTransfer();
                                depositionArm.resetDepoArmAuto();
                            }));
                        }
                    } else if (transfer) {
                        transfer = false;
                        scheduler.add(new Delay(robot.depoClaw::hasSample, () -> completed = true));
                        //transfer
                    }
                }
            }

            @Override
            public boolean finishedDriving() {
                boolean result = follower.getCurrentTValue() > 0.75 && driving;

                if (result) {
                    driving = false;
                }

                return result;
            }

            public void setDepositionComplete() {
                depositionComplete = true;
                intakeFourbar.intakePreloadAuto();
                robot.hslides.runToPositionAuto(hSlideMotor.MAX_ETENSION - 25, false);
                robot.intake.setPower(1f);
                robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                scheduler.add(new Delay(() -> robot.colorSensor.getColor() == ITDColor.DetectionColor.Yellow, () -> transfer = true)
                        .setCancelation(2000, () -> {
                            depo = false;
                            completed = true;
                        }));
            }
        };
    }

    public AutonomousEnumeratedAction generateThirdSampleDepo() {
        return new AutonomousEnumeratedAction() {
            private boolean depositionComplete = !depo;
            private boolean turretMovementComplete = false;

            @Override
            protected void init() {
                if (!depositionComplete) {
                    scheduler.delays.add(new Delay(200, () -> {
                        if (robot.hslides.getCurrentState() != hSlideMotor.HslideState.OUT) {
                            robot.hslides.runToPositionAuto((ITDConstants.HSLIDES_MAX - 25) / 2, false);
                        }

                        intakeFourbar.middlePosition();
                    }));

                    robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
                    depositionArm.autoBasketDepo((ITDConstants.DEPO_TURRET_AUTO_BASKET + ITDConstants.DEPO_TURRET_AUTO_BASKET_2) / 2, () -> turretMovementComplete = true);
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                } else {
                    setDepositionComplete();
                }
            }

            @Override
            protected void loop() {
                if (driving) {
                    finishedDriving();
                } else {
                    if (!depositionComplete) {
                        if (turretMovementComplete && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 20 && turretMovementComplete) {
                            robot.depoClaw.open();
                            robot.depoTilt.sampleDepoAutoDownFinal();

                            scheduler.add(new Delay(450, () -> {
                                setDepositionComplete();
                                robot.vslides.startTransfer();
                                depositionArm.resetDepoArmAuto();
                            }));
                        }
                    }
                }
            }

            @Override
            public boolean finishedDriving() {
                boolean result = follower.getCurrentTValue() > 0.75 && driving;

                if (result) {
                    driving = false;
                }

                return result;
            }

            public void setDepositionComplete() {
                depositionComplete = true;
                completed = true;
            }
        };
    }

    public AutonomousEnumeratedAction generateSubCycleDepo() {
        return new AutonomousEnumeratedAction() {
            private boolean depositionRaised = false;

            @Override
            protected void init() {
                //transfer
                scheduler.add(new Delay(() -> follower.getCurrentTValue() >= 0.35 && followerManager.getCurrentChainIndex() == autoState.ordinal(), () -> {
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
                    depositionArm.autoBasketDepoSub(ITDConstants.DEPO_TURRET_AUTO_BASKET, () -> depositionRaised = true);
                }));
            }

            @Override
            protected void loop() {
                if (depositionRaised && finishedDriving() && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 20) {
                    robot.depoClaw.open();
                    scheduler.add(new Delay(100, () -> {
                        completed = true;
                        scheduler.add(new Delay(() -> robot.depoClaw.reached(DepoClawServo.ClawVoltageState.OPENED), () -> {
                            scheduler.add(new Delay(100, () -> {
                                completed = true;
                            }));
                        }));
                    }));
                }
            }

            @Override
            public boolean finishedDriving() {
                return follower.getCurrentTValue() >= 0.92 && followerManager.getCurrentChainIndex() == autoState.ordinal() && followerManager.distanceFromTarget() <= 4 && driving;
            }
        };
    }

    private Point getLastPoint(PathChain pathChain) {
        return pathChain.getPath(pathChain.size()).getLastControlPoint();
    }

    public boolean update() {
        return actions.get(autoState).update();
    }

    public AutoState getAutoState() {
        return autoState;
    }

    public void setAutoState(AutoState state) {
        this.autoState = state;
        driving = true;
        depo = true;
    }

    public AutonomousEnumeratedAction getAutoStateAction(AutoState state) {
        return actions.get(state);
    }

    public AutoState getNextState() {
        int currentState = autoState.ordinal();
        int nextState = (currentState + 1) % AutoState.values().length;
        return AutoState.values()[nextState];
    }

    public boolean isDriving() {
        return driving;
    }

    public boolean isDepo() {
        return depo;
    }
}
