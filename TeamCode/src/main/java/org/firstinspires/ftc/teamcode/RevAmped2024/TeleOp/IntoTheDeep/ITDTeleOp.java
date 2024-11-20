package org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.ITDMechanisms.Deposition.Deposition;
import revAmped.components.ITDMechanisms.ITDRevAmpedGamepad;
import revAmped.components.ITDMechanisms.Intake.ITDColorSensor;
import revAmped.components.ITDMechanisms.Intake.Intake;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.components.MathUtil.MovingAverage;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

@TeleOp(name = "ITD TeleOp", group = "Game")
public class ITDTeleOp extends OpMode {
    private RobotRevampedITD robot;
    private Intake intake;
    private Deposition depo;
    private ITDRevAmpedGamepad gamepad_1;
    private ITDRevAmpedGamepad gamepad_2;
    private DelayManager delays;
    private boolean firstCycle = true;

    @Override
    public void init() {
        gamepad_1 = new ITDRevAmpedGamepad(gamepad1, 0.3f);
        gamepad_2 = new ITDRevAmpedGamepad(gamepad2, 0.3f);
        gamepad_1.setLED(0,0,0, Gamepad.LED_DURATION_CONTINUOUS);
        gamepad_2.setLED(0,0,0, Gamepad.LED_DURATION_CONTINUOUS);
        delays = new DelayManager();
    }

    @Override
    public void start() {
        robot = new RobotRevampedITD(this, AllianceColorInstance.getAllianceColor(), AllianceColorInstance.getStartPose());
        robot.setBulkReadManual();
        robot.teleopInit();
        intake = new Intake(robot,delays,gamepad_1,gamepad_2);
        depo = new Deposition(robot,delays,gamepad_1,gamepad_2);

        robot.vslides.resetPosition();
        robot.hslides.resetPosition();
    }

    @Override
    public void loop() {
        //TODO: Try-Catch Everything Before Competition

        try {
            //Update Functions - Called Once at Start of Every Loop
            robot.update(true);
            gamepad_1.update();
            gamepad_2.update();
            delays.update();
            intake.update();
            depo.update();
            //TODO: DELETE
            telemetry.update();

            if (firstCycle) {
                if (!robot.hSwitch.isTouch()) {
                    robot.hslides.retract();
                    delays.add(new Delay(robot.hSwitch::isTouch, () -> {
                        robot.hslides.stop();
                        robot.hslides.resetPosition();
                    }));
                }

                firstCycle = false;
            }

            // Arcade Drive
            // The last 3rd and 4th parameters can be tuned to driver's preference.
            // The 3rd parameter changes the minimum the joystick should move in order to count.
            // The 4th parameter changes the angle between the joysticks to create better strafing and combat unwanted strafing.
            // The 5th parameter is the maxPower (from 0 to 1, keep at 1 unless special cases)
            robot.drive.arcadeDrive(gamepad_1, gamepad_1.a.isToggled(), 0.5f, 0.15f, (float) Math.tan(Math.toRadians(15)), 1f);

            //Change alliance colors (for intake)
            if (gamepad_1.dpad_up.isToggled()) {
                robot.setAllianceColor(RobotRevampedITD.AllianceColor.None);
            } else if (gamepad_1.dpad_down.isPress()) {
                AllianceColorInstance.handleAllianceColor(robot);
            }

            //Extend Hslide
            if (gamepad_1.left_bumper.isPress()) {
                intake.fullExtend();
            }

            //Transfer
            if (gamepad_1.right_bumper.isPress()) {
                intake.transfer();
            }

            //Wrist
            depo.JoystickToWristPosition(gamepad_2.left_stick_x, -gamepad_2.left_stick_y);

            //Intake Goes Down
            if (gamepad_2.b.isPress() && robot.intakeFlipper.getPositionFaster() != ITDConstants.INTAKE_FLIPPER_COLLECT) {
                intake.intakeDown();
            } else if (gamepad_2.b.isPress() && robot.intakeFlipper.getPositionFaster() == ITDConstants.INTAKE_FLIPPER_COLLECT) {
                intake.intakeEdgeSamples();
            }

            //High Basket Drop Depo
            if (gamepad_2.dpad_up.isPress() && robot.depoArm.getPositionFaster() != ITDConstants.DEPO_ARM_HIGH_RUNG) {
                depo.highBasketDepo();
            }

            //Low Basket Drop Depo
            else if (gamepad_2.dpad_right.isPress() && robot.depoArm.getPositionFaster() != ITDConstants.DEPO_ARM_HIGH_RUNG) {
                depo.lowBasketDepo();
            }

            //Specimen Deposit
            else if (gamepad_2.dpad_down.isPress() && depo.isSpecimen()) {
                depo.specimenRungDepo(false);
            } else if (gamepad_2.dpad_down.isPress()) {
                depo.giveToHumanPlayer();
            }
            else if (gamepad_2.dpad_left.isPress()) {
                depo.specimenRungDepo(true);
            }

            //Toggle Wrist Override
            if (gamepad_1.dpad_right.isPress()) {
                depo.swapWristOverride();
            }

            //Vslide Finetune
            if (Math.abs(gamepad_2.right_stick_y) > 0.3f) {
                robot.vslides.finetune(gamepad_2.fineTune(-gamepad_2.right_stick_y, ITDConstants.VSLIDE_MAX));
            }

            //Toggle Claw
            if (gamepad_2.a.isPress()) {
                depo.clawToggle();
            }

            //Specimen Intake
            if (gamepad_2.x.isPress()) {
                depo.specimenIntake();
            }

            //Transfer/Collapse
            if (gamepad_2.y.isPress() && robot.intakeFlipper.getPositionFaster() == ITDConstants.INTAKE_FLIPPER_COLLECT && robot.getAllianceColor() == RobotRevampedITD.AllianceColor.None) {
                intake.transfer();
            } else if (gamepad_2.y.isPress()) {
                depo.collapse();
            }

            //Hslides Finetune Upwards
            if (gamepad_2.left_trigger > 0.15f && robot.hslides.getMode() == DcMotor.RunMode.RUN_TO_POSITION) {
                intake.extend(robot.hslides.getCurrentPosition() + Math.round(gamepad_2.left_trigger * 20));
            }
            if (gamepad_2.right_trigger > 0.15f && robot.hslides.getMode() == DcMotor.RunMode.RUN_TO_POSITION) {
                intake.extend(robot.hslides.getCurrentPosition() - Math.round(gamepad_2.right_trigger * 20));
            }

            //Outtake
            if (gamepad_2.left_bumper.isPress()) {
                robot.intake.setPowerFaster(-0.5f);
            }
            if (gamepad_2.left_bumper.isReleased()) {
                robot.intake.setPowerFaster(0f);
            }

            //Trapdoor
            if (gamepad_2.right_bumper.isTrue() && robot.intakeFlipper.getPositionFaster() == ITDConstants.INTAKE_FLIPPER_COLLECT) {
                robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_OPEN);
            }
            if (gamepad_2.right_bumper.isReleased()) {
                robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED);
            }

            //Intake
            if (gamepad_2.left_trigger_button.isTrue()) {
                robot.intake.setPowerFaster(1f);
            }
            if (gamepad_2.left_trigger_button.isReleased()) {
                robot.intake.setPowerFaster(0f);
            }

            if (gamepad_1.right_trigger_button.isPress()) {
                intake.manualTransfer(7/255f);
            }

            if (gamepad_1.left_trigger_button.isPress()) {
                intake.manualTransfer(-7/255f);
            }

        } catch (Exception e) {}
    }

    public void stop() {
        try {
            AllianceColorInstance.reset();
            delays.clear();

            if (robot != null) {
                robot.close();
            }
        } catch (Exception e) {}
    }
}