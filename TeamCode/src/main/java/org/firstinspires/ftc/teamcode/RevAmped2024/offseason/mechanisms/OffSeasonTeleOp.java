package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.localization.Matrix;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.Intake;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeWristServo;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.GamepadDevices.RevAmpedGamepad;
import revAmped.components.MathUtil.Vector;
import revAmped.components.Misc.RevAmpedOpMode;

@TeleOp(name = "OffSeasonTeleOp", group = "OffSeason")
public class OffSeasonTeleOp extends ITDRevAmpedOpMode {
    public Robot robot;
    private RevAmpedGamepad gamepad_1;
    private RevAmpedGamepad gamepad_2;
    private boolean specMode = false;

    public enum CycleState {
        INTAKE(new Vector(1, 1, 0, 0, 0)),
        NEUTRAL(new Vector(1, 1, 1, 1, 0)),
        BASKET_DEPO(new Vector(0, 1, 1, 0, 0)),
        SPEC_INTAKE(new Vector(1, 1, 0, 1, 1)),
        SPEC_DEPO(new Vector(0, 1, 0, 1, 1));

        private final Vector transitionStates;
        private static Matrix transitionMatrix;

        CycleState(Vector transitionStates) {
            this.transitionStates = transitionStates;
        }

        public Vector getTransitionStates() {
            return transitionStates;
        }

        public static Matrix getTransitionMatrix() {
            if (transitionMatrix == null) {
                transitionMatrix = new Matrix(new double[][] {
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
        robot = new Robot(this, Robot.AllianceColor.None);
        gamepad_1 = new RevAmpedGamepad(gamepad1);
        gamepad_2 = new RevAmpedGamepad(gamepad2);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
    }

    @Override
    public void RevAmpedLoop() {
        robot.drivetrain.arcadeDrive(gamepad_1, false, robot.intakeArm().getCurrentState() == IntakeArmServo.ArmState.NEUTRAL_LOWER && currentState == CycleState.INTAKE);

        if (gamepad_2.dpad_down.isPress()) {
            robot.toggleAllianceColor();
        }

        if (gamepad_2.dpad_up.isPress()) {
            specMode = true;
        }

        if (gamepad_1.right_bumper.isPress()) {
            transition(() -> {
                int targetPos = robot.hslides.getTargetPosition() < HslideMotor.HALF_EXTENSION ? HslideMotor.FULL_EXTENSION/2 : HslideMotor.FULL_EXTENSION;
                robot.hslides.setCurrentState(HslideMotor.HslideMotorState.OUT, targetPos);
                robot.intake.setCurrentState(Intake.IntakeState.NEUTRAL_LOWER);
            }, CycleState.INTAKE);
        }

        if (gamepad_1.left_bumper.isPress()) {
            transition(() -> {
                robot.hslides.setCurrentState(HslideMotor.HslideMotorState.OUT);
                robot.intake.setCurrentState(Intake.IntakeState.NEUTRAL_LOWER);
            }, CycleState.INTAKE);
        }

        if (Math.abs(gamepad_2.left_stick_y) > 0.3f) {
            transition(() -> robot.hslides.finetune((int) (30 * -gamepad_2.left_stick_y)), CycleState.INTAKE);
        }

        if (gamepad_1.y.isPress()) {
            transition(() -> {
                robot.hslides.retract();
                scheduler.add(new Delay(() -> robot.hslides.getCurrentPosition() < HslideMotor.HALF_EXTENSION, () -> robot.intake.setCurrentState(Intake.IntakeState.TRANSFER)));
                scheduler.add(new Delay(
                        () -> robot.hslides.getCurrentState() == HslideMotor.HslideMotorState.IN,
                        () -> scheduler.add(new Delay(200, () -> {
                            robot.intakeClaw().open();
                            scheduler.add(new Delay(500, () -> robot.intake.setCurrentState(Intake.IntakeState.NEUTRAL_HIGHER)));
                        }))
                ));
            }, CycleState.NEUTRAL);
        }

        if (gamepad_1.dpad_down.isPress()) {
            transition(() -> {robot.hslides.retract(); scheduler.add(new Delay(() -> robot.hslides.getCurrentPosition() < HslideMotor.HALF_EXTENSION, () -> robot.intake.setCurrentState(Intake.IntakeState.DROP_TO_HUMAN_PLAYER)));}, CycleState.SPEC_INTAKE);
        }

        if (gamepad_1.a.isPress()) {
            switch (currentState) {
                case SPEC_INTAKE -> robot.intakeClaw().setCurrentState(IntakeClawServo.ClawState.OPEN);
                case INTAKE -> transition(() -> {
                    robot.intake.setCurrentState(Intake.IntakeState.INTAKE);
                    scheduler.add(new Delay(200, robot.intake::clawGrabWithoutColorSensor));
                    },CycleState.NEUTRAL);
            }
        }

        if (currentState == CycleState.INTAKE) {
            if (gamepad_1.dpad_right.isPress()) robot.intakeWrist().setCurrentState(IntakeWristServo.WristState.INTAKE_45);
            else if (gamepad_1.dpad_down.isPress()) robot.intakeWrist().setCurrentState(IntakeWristServo.WristState.INTAKE_PERP);
            else if (gamepad_1.dpad_left.isPress()) robot.intakeWrist().setCurrentState(IntakeWristServo.WristState.INTAKE_135);
            else if (gamepad_1.dpad_up.isPress()) robot.intakeWrist().setCurrentState(IntakeWristServo.WristState.INTAKE);
        }
    }

    @Override
    public void update() {
        robot.update();
        gamepad_1.update();
        gamepad_2.update();
        telemetry.addData("hslideCurrent",robot.hslides.motor.getCurrent(CurrentUnit.AMPS));
        telemetry.update();
    }

    @Override
    public Robot.OpModeType getOpModeType() {
        return Robot.OpModeType.TELEOP;
    }

    private void transition(Runnable command, CycleState cycleState) {
        if (currentState.getTransitionStates().get(cycleState.ordinal()) > 0) {
            command.run();
            currentState = cycleState;
        }
    }
}
