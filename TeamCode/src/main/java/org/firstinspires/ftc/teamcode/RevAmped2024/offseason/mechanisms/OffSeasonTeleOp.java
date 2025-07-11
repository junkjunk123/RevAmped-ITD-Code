package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.Intake;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeWristServo;

import revAmped.components.GamepadDevices.RevAmpedGamepad;
import revAmped.components.Misc.RevAmpedOpMode;

@TeleOp(name = "OffSeasonTeleOp", group = "OffSeason")
public class OffSeasonTeleOp extends RevAmpedOpMode {
    public RobotRevAmpedDecodeOffSeason robot;
    private RevAmpedGamepad gamepad_1;
    private RevAmpedGamepad gamepad_2;

    @Override
    public void RevAmpedInit() {
        robot = new RobotRevAmpedDecodeOffSeason(this, RobotRevAmpedDecodeOffSeason.AllianceColor.None);
        gamepad_1 = new RevAmpedGamepad(gamepad1);
        gamepad_2 = new RevAmpedGamepad(gamepad2);
    }

    @Override
    public void RevAmpedLoop() {
        robot.drivetrain.arcadeDrive(gamepad_1, false);

        if (gamepad_2.dpad_down.isPress()) {
            robot.toggleAllianceColor();
        }

        if (gamepad_1.right_bumper.isPress()) {
            int targetPos = robot.hslides.getTargetPosition() < HslideMotor.FULL_EXTENSION / 2? HslideMotor.FULL_EXTENSION/2 : HslideMotor.FULL_EXTENSION;
            robot.hslides.setCurrentState(HslideMotor.HslideMotorState.OUT, targetPos);
            robot.intake.setCurrentState(Intake.IntakeState.INTAKE);
        }

        if (gamepad_1.left_bumper.isPress()) {
            robot.hslides.setCurrentState(HslideMotor.HslideMotorState.OUT);
            robot.intake.setCurrentState(Intake.IntakeState.INTAKE);
        }

        if (Math.abs(gamepad_2.left_stick_y) > 0.3f && robot.hslides.getCurrentState() == HslideMotor.HslideMotorState.OUT) {
            robot.hslides.finetune((int) (30 * -gamepad_2.left_stick_y));
        }

        if (gamepad_1.y.isPress()) {
            if (robot.intake.getCurrentState() == Intake.IntakeState.INTAKE || robot.hslides.getCurrentState() == HslideMotor.HslideMotorState.OUT) {
                robot.hslides.setCurrentState(HslideMotor.HslideMotorState.RETRACTION);
                robot.intake.setCurrentState(Intake.IntakeState.TRANSFER);
            }
        }

        if (gamepad_1.dpad_down.isPress()) {
            robot.intake.setCurrentState(Intake.IntakeState.DROP_TO_HUMAN_PLAYER);
        }

        if (gamepad_1.a.isPress()) {
            switch (robot.intake.getCurrentState()) {
                case DROP_TO_HUMAN_PLAYER -> robot.intakeClaw().setCurrentState(IntakeClawServo.ClawState.OPEN);
                case INTAKE -> robot.intake.clawGrab();
            }
        }

        if (robot.intake.getCurrentState() == Intake.IntakeState.INTAKE) {
            if (gamepad_1.dpad_down.isPress()) robot.intakeWrist().setCurrentState(IntakeWristServo.WristState.INTAKE_45);
            else if (gamepad_1.dpad_left.isPress()) robot.intakeWrist().setCurrentState(IntakeWristServo.WristState.INTAKE_PERP);
            else if (gamepad_1.dpad_right.isPress()) robot.intakeWrist().setCurrentState(IntakeWristServo.WristState.INTAKE_135);
        }
    }

    @Override
    public void update() {
        robot.update();
        gamepad_1.update();
        gamepad_2.update();
    }

    @Override
    public RobotRevAmpedDecodeOffSeason.OpModeType getOpModeType() {
        return RobotRevAmpedDecodeOffSeason.OpModeType.TELEOP;
    }
}
