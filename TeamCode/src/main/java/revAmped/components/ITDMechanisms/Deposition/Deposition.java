package revAmped.components.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.ITDMechanisms.ITDRevAmpedGamepad;
import revAmped.components.ITDMechanisms.RobotRevampedITD;

public class Deposition {
    private final DelayManager delays;
    private final RobotRevampedITD robot;
    private boolean specimen = false;
    private ITDRevAmpedGamepad gamepad1;
    private ITDRevAmpedGamepad gamepad2;
    private boolean wristOverride = false;
    private boolean canUseWrist = true;

    public Deposition(RobotRevampedITD robot, DelayManager delays) {
        this.robot = robot;
        this.delays = delays;
    }

    public enum WristPosition {
        LEFT,
        RIGHT,
        PERPENDICULAR,
        REST
    }

    public Deposition(RobotRevampedITD robot, DelayManager delays, ITDRevAmpedGamepad gamepad1, ITDRevAmpedGamepad gamepad2) {
        this.delays = delays;
        this.robot = robot;
        this.gamepad1 = gamepad1;
        this.gamepad2 = gamepad2;
    }

    public void highBasketDepo() {
        robot.vslides.runToPosition(ITDConstants.VSLIDE_HIGH_BASKET);
        canUseWrist = false;
        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, this::highBasketDepositionArmExtension));
        delays.add(new Delay(() -> Math.abs(robot.vslides.getAveragedPosition() - ITDConstants.VSLIDE_HIGH_BASKET) < 25, () -> canUseWrist = true));
    }

    public void lowBasketDepo() {
        robot.vslides.runToPosition(ITDConstants.VSLIDE_LOW_BASKET);
        canUseWrist = false;
        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, this::lowBasketDepositionArmExtension));
        delays.add(new Delay(() -> Math.abs(robot.vslides.getAveragedPosition() - ITDConstants.VSLIDE_LOW_BASKET) < 25, () -> canUseWrist = true));
    }

    public void VHSlidesInit() {
        robot.VHSlide.setPositionFaster(ITDConstants.VH_SLIDE_REST);
    }

    public void retractVSlides() {
        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_UP);
        robot.vslides.retract(() -> delays.add(new Delay(500, () -> robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_COLLECT))));
    }

    private void highBasketDepositionArmExtension() {
        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_CLOSED);
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_HIGH_BASKET);
        robot.depoTilt.setPositionFaster(ITDConstants.DEPO_TILT_HIGH_BASKET);
        delays.add(new Delay(500,() -> {robot.VH_MGN.setPositionFaster(ITDConstants.VH_MGN_HIGH_BASKET);}));
       // robot.depoWrist.setPositionFaster(ITDConstants.DEPO_WRIST_BASKET);
    }

    private void lowBasketDepositionArmExtension() {
        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_CLOSED);
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_LOW_BASKET);
        robot.depoTilt.setPositionFaster(ITDConstants.DEPO_TILT_LOW_BASKET);
        delays.add(new Delay(500,() -> {robot.VH_MGN.setPositionFaster(ITDConstants.VH_MGN_HIGH_BASKET);}));
        // robot.depoWrist.setPositionFaster(ITDConstants.DEPO_WRIST_BASKET);
    }

    public void closeClaw() {
        if (!(robot.depoArm.getPositionFaster() == ITDConstants.DEPO_ARM_NEUTRAL)) {
            if (robot.depoArm.getPositionFaster() != ITDConstants.DEPO_ARM_REST) {
                robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_CLOSED);
            } else {
                robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_LOOSE_CLOSED);
            }
        }
    }

    private void openClaw() {
        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
    }

    private void specimenDepositArmExtension() {
        canUseWrist = true;
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_HIGH_RUNG);
        robot.depoTilt.setPositionFaster(ITDConstants.DEPO_TILT_HIGH_RUNG);
        delays.add(new Delay(500,() -> canUseWrist = true));
        //robot.depoWrist.setPositionFaster(ITDConstants.DEPO_WRIST_PERPENDICULAR);
    }

    public void specimenRungDepo(boolean useVHSlides) {
        wristOverride = false;
        canUseWrist = false;
        robot.vslides.runToPosition(ITDConstants.VSLIDE_SPECIMEN_HIGH_RUNG);

        if (useVHSlides) {
            robot.VHSlide.setPositionFaster(ITDConstants.VHSLIDE_SLIDE_SPECIMEN_DEPO);
            robot.VH_MGN.setPositionFaster(ITDConstants.VH_MGN_SPECIMEN_DEPO);
        }

        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, this::specimenDepositArmExtension));
    }

    private void specimenIntakeArmExtension() {
        canUseWrist = false;
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_SPECIMEN_INTAKE);
        robot.depoTilt.setPositionFaster(ITDConstants.DEPO_TILT_SPECIMEN_INTAKE);
        robot.depoWrist.setPositionFaster(ITDConstants.DEPO_WRIST_REST);
        robot.VH_MGN.setPositionFaster(ITDConstants.VH_MGN_SPECIMEN_INTAKE);
        delays.add(new Delay(500,this::retractVSlides));
        delays.add(new Delay(robot.vSwitch::isTouch, this::openClaw));
        delays.add(new Delay(500,() -> canUseWrist = true));
    }

    public void specimenIntake() {
        specimen = true;

        if (!(robot.depoArm.getPositionFaster() == ITDConstants.DEPO_ARM_WING_DROPOFF)) {
            robot.vslides.runToPosition(ITDConstants.VSLIDE_MIN+50);
            delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, this::specimenIntakeArmExtension));
        } else {
            retractVSlides();
        }
    }

    public void collapseFromRungDeposit() {
        specimen = false;
        VHSlidesInit();
        retractVSlides();
        resetDepoArm();
    }

    public void resetDepoArm() {
        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_CLOSED);
        robot.depoWrist.setPositionFaster(ITDConstants.DEPO_WRIST_REST);
        robot.depoTilt.setPositionFaster(ITDConstants.DEPO_TILT_NEUTRAL);
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_NEUTRAL);
        robot.VH_MGN.setPositionFaster(ITDConstants.VH_MGN_NEUTRAL);
        robot.VHSlide.setPositionFaster(ITDConstants.VH_SLIDE_NEUTRAL);
        wristOverride = false;
    }

    public void collapseFromBasketDeposit() {
        resetDepoArm();
        VHSlidesInit();
        retractVSlides();
    }

    public void clawToggle() {
        if (robot.depoClaw.getPositionFaster() == ITDConstants.DEPO_CLAW_OPEN) {
            closeClaw();
        } else {
            openClaw();
        }
    }

    public void collapse() {
        wristOverride = false;
        canUseWrist = false;

        if (specimen) {
            collapseFromRungDeposit();
        } else {
            collapseFromBasketDeposit();
        }

        if (gamepad1 != null && gamepad2 != null) {
            gamepad1.setLED(0, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
            gamepad2.setLED(0,0,0,Gamepad.LED_DURATION_CONTINUOUS);
        }

        robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED);
    }

    public void setWristPosition(WristPosition position) {
        if (canUseWrist) {
            wristOverride = true;
            if (position == WristPosition.REST) {
                robot.depoWrist.setPositionFaster(ITDConstants.DEPO_WRIST_REST);
            } else if (position == WristPosition.RIGHT) {
                if (robot.depoArm.getPositionFaster() == ITDConstants.DEPO_ARM_HIGH_RUNG) {
                    robot.depoWrist.setPositionFaster(ITDConstants.DEPO_WRIST_RIGHT_DIAGONAL_RUNG);
                } else {
                    robot.depoWrist.setPositionFaster(ITDConstants.DEPO_WRIST_RIGHT_DIAGONAL_BASKET);
                }
            } else if (position == WristPosition.LEFT) {
                if (robot.depoArm.getPositionFaster() == ITDConstants.DEPO_ARM_HIGH_RUNG) {
                    robot.depoWrist.setPositionFaster(ITDConstants.DEPO_WRIST_LEFT_DIAGONAL_RUNG);
                } else {
                    robot.depoWrist.setPositionFaster(ITDConstants.DEPO_WRIST_LEFT_DIAGONAL_BASKET);
                }
            } else if (position == WristPosition.PERPENDICULAR) {
                if (robot.depoArm.getPositionFaster() == ITDConstants.DEPO_ARM_HIGH_RUNG) {
                    robot.depoWrist.setPositionFaster(ITDConstants.DEPO_WRIST_PERPENDICULAR);
                    ;
                } else if (robot.depoArm.getPositionFaster() == ITDConstants.DEPO_ARM_HIGH_BASKET ||
                        robot.depoArm.getPositionFaster() == ITDConstants.DEPO_ARM_LOW_BASKET) {
                    robot.depoWrist.setPositionFaster(ITDConstants.DEPO_WRIST_BASKET);
                }
            }
        }
    }

    public void JoystickToWristPosition(float x, float y) {
        if (robot.depoArm.getPositionFaster() != ITDConstants.DEPO_ARM_REST || robot.depoArm.getPositionFaster() != ITDConstants.DEPO_ARM_NEUTRAL) {
            if (y >= 0.85f) {
                setWristPosition(Deposition.WristPosition.PERPENDICULAR);
            } else if (y <= -0.85f) {
                setWristPosition(Deposition.WristPosition.REST);
            } else if (x <= -0.85f) {
                setWristPosition(Deposition.WristPosition.RIGHT);
            }
            if (x >= 0.75f) {
                setWristPosition(Deposition.WristPosition.LEFT);
            }
        }
    }

    public boolean isSpecimen() {
        return specimen;
    }

    public void giveToHumanPlayer() {
        canUseWrist = false;
        robot.vslides.runToPosition(ITDConstants.VSLIDE_MIN + 50);
        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, () -> {robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_WING_DROPOFF); robot.VH_MGN.setPositionFaster(ITDConstants.VH_MGN_SPECIMEN_INTAKE);}));
    }

    public void update() {
        if (robot.depoClaw.getPositionFaster() == ITDConstants.DEPO_CLAW_OPEN && robot.depoArm.getPositionFaster() == ITDConstants.DEPO_ARM_SPECIMEN_INTAKE
            && robot.depoTilt.getPositionFaster() == ITDConstants.DEPO_TILT_SPECIMEN_INTAKE && robot.clawDistanceSensor.canGrabSample()) {
            gamepad1.rumble();
            gamepad2.rumble();
        }

        if (canUseWrist) {
            if (robot.getAllianceColor() != RobotRevampedITD.AllianceColor.None && !wristOverride) {
                if (robot.depoArm.getPositionFaster() == ITDConstants.DEPO_ARM_HIGH_RUNG) {
                    robot.depoWrist.setPositionFaster(robot.pinpoint.findWristPosition(false));
                } else if (robot.depoArm.getPositionFaster() == ITDConstants.DEPO_ARM_HIGH_BASKET ||
                        robot.depoArm.getPositionFaster() == ITDConstants.DEPO_ARM_LOW_BASKET) {
                    robot.depoWrist.setPositionFaster(robot.pinpoint.findWristPosition(true));
                }
            } else if (!wristOverride) {
                if (robot.depoArm.getPositionFaster() == ITDConstants.DEPO_ARM_HIGH_RUNG) {
                    robot.depoWrist.setPositionFaster(ITDConstants.DEPO_WRIST_PERPENDICULAR);
                } else if (robot.depoArm.getPositionFaster() == ITDConstants.DEPO_ARM_HIGH_BASKET ||
                        robot.depoArm.getPositionFaster() == ITDConstants.DEPO_ARM_LOW_BASKET) {
                    robot.depoWrist.setPositionFaster(ITDConstants.DEPO_WRIST_BASKET);
                }
            }
        } else {
            robot.depoWrist.setPositionFaster(ITDConstants.DEPO_WRIST_REST);
        }

        if (robot.depoArm.getPositionFaster() == ITDConstants.DEPO_ARM_REST || robot.depoArm.getPositionFaster() == ITDConstants.DEPO_ARM_NEUTRAL) {
            canUseWrist = false;
            wristOverride = false;
        }
    }

    public void swapWristOverride() {
        wristOverride = !wristOverride;
    }
}
