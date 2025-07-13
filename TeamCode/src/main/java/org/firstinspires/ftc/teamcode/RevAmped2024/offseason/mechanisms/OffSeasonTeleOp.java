package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms;

import com.pedropathing.localization.Matrix;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.Intake;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeWristServo;

import java.util.ArrayList;
import java.util.List;

import revAmped.components.GamepadDevices.RevAmpedGamepad;
import revAmped.components.MathUtil.Vector;
import revAmped.components.Misc.RevAmpedOpMode;

@TeleOp(name = "OffSeasonTeleOp", group = "OffSeason")
public class OffSeasonTeleOp extends RevAmpedOpMode {
    public RobotRevAmpedDecodeOffSeason robot;
    private RevAmpedGamepad gamepad_1;
    private RevAmpedGamepad gamepad_2;
    private boolean specMode = false;

    private enum CycleState {
        INTAKE,
        NEUTRAL,
        BASKET_DEPO,
        SPEC_INTAKE,
        SPEC_DEPO;

        private final Vector transitionStates;
        private static Matrix transitionMatrix;

        CycleState(Vector transitionStates) {
            this.transitionStates = transitionStates;
        }

        CycleState() {
            this(new Vector());
        }

        public Vector getTransitionStates() {
            return transitionStates;
        }

        public static Matrix getTransitionMatrix() {
            if (transitionMatrix == null) {
                transitionMatrix = new Matrix(new double[][]{
                        INTAKE.getTransitionStates().values(),
                        NEUTRAL.getTransitionStates().values(),
                        BASKET_DEPO.getTransitionStates().values(),
                        SPEC_INTAKE.getTransitionStates().values(),
                        SPEC_DEPO.getTransitionStates().values()
                });
            }

            return transitionMatrix;
        }
    }
    private CycleState currentState = CycleState.NEUTRAL;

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

        if (gamepad_2.dpad_up.isPress()) {
            specMode = true;
        }

        if (gamepad_1.right_bumper.isPress()) {
            transition(() -> {
                int targetPos = robot.hslides.getTargetPosition() < HslideMotor.FULL_EXTENSION / 2? HslideMotor.FULL_EXTENSION/2 : HslideMotor.FULL_EXTENSION;
                robot.hslides.setCurrentState(HslideMotor.HslideMotorState.OUT, targetPos);
                robot.intake.setCurrentState(Intake.IntakeState.INTAKE);
            }, CycleState.INTAKE);
        }

        if (gamepad_1.left_bumper.isPress()) {
            transition(() -> {
                robot.hslides.setCurrentState(HslideMotor.HslideMotorState.OUT);
                robot.intake.setCurrentState(Intake.IntakeState.INTAKE);
            }, CycleState.INTAKE);
        }

        if (Math.abs(gamepad_2.left_stick_y) > 0.3f) {
            transition(() -> robot.hslides.finetune((int) (30 * -gamepad_2.left_stick_y)), CycleState.INTAKE);
        }

        if (gamepad_1.y.isPress()) {
            if (robot.intake.getCurrentState() == Intake.IntakeState.INTAKE || robot.hslides.getCurrentState() == HslideMotor.HslideMotorState.OUT) {
                transition(() -> {
                    robot.hslides.setCurrentState(HslideMotor.HslideMotorState.RETRACTION);
                    robot.intake.setCurrentState(Intake.IntakeState.TRANSFER);
                }, CycleState.NEUTRAL);
            }
        }

        if (gamepad_1.dpad_down.isPress()) {
            transition(() -> robot.intake.setCurrentState(Intake.IntakeState.DROP_TO_HUMAN_PLAYER), CycleState.SPEC_INTAKE);
        }

        if (gamepad_1.a.isPress()) {
            switch (currentState) {
                case SPEC_INTAKE -> robot.intakeClaw().setCurrentState(IntakeClawServo.ClawState.OPEN);
                case INTAKE -> transition(() -> robot.intake.clawGrab(!specMode), CycleState.NEUTRAL);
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

    private void transition(Runnable command, CycleState cycleState) {
        if (currentState.getTransitionStates().get(cycleState.ordinal()) > 0) {
            command.run();
            currentState = cycleState;
        }
    }
}
