package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.GyroHandler;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.SpecimenMethods;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.ITDRevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.Scheduler;

@TeleOp(name = "SpecimenDepoTest", group = "Test")
public class SpecimenDepoTest extends OpMode {
    private RobotRevampedITD robot;
    private ITDRevAmpedGamepad gamepad_1;
    private ITDRevAmpedGamepad gamepad_2;
    private SpecimenMethods specimenMethods;
    private Scheduler scheduler;

    @Override
    public void init() {
        robot = new RobotRevampedITD(this);
        gamepad_1 = new ITDRevAmpedGamepad(gamepad1);
        gamepad_2 = new ITDRevAmpedGamepad(gamepad2);
        scheduler = new Scheduler();
        GyroHandler gyro = new GyroHandler(robot);
        specimenMethods = new SpecimenMethods(new DepositionArm(gyro, robot, scheduler.delays), gyro, robot, scheduler.delays, gamepad_1, gamepad_2, new IntakeFourbar(robot, scheduler.delays));
    }

    @Override
    public void loop() {
        robot.update();
        scheduler.update();
        specimenMethods.update();
        gamepad_1.update();
        gamepad_2.update();

        robot.drive.arcadeDrive(gamepad_1, gamepad_1.a.isToggled(), 0.5f, 0.15f, (float) Math.tan(Math.toRadians(15)), 1f, false);

        if (gamepad_1.x.isPress()) {
            specimenMethods.specimenIntake();
        }

        if (gamepad_1.a.isPress()) {
            if (robot.depoClaw.getCurrentState() == DepoClawServo.ClawState.OPEN) {
                robot.depoClaw.close();
            } else {
                robot.depoClaw.open();
            }
        }

        if (gamepad_1.dpad_left.isPress()) {
            robot.vslides.runToPosition(ITDConstants.VSLIDE_DOWN_CLIP - 20);
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.DOWN_CLIP);
            scheduler.delays.add(new Delay(500, () -> {
                robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP);
                robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
                robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, ITDConstants.AUTO_RUNG_ARM_FINAL);
                robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.AUTO_RUNG_TILT_FINAL);
            }));
        }

        if (gamepad_1.b.isPress()) {
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.AUTO_RUNG_TILT_INITIAL);
            robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
            robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO, ITDConstants.VHSLIDE_AUTO_RUNG_DEPO);
            robot.vslides.runToPosition(200);
        }
    }
}
