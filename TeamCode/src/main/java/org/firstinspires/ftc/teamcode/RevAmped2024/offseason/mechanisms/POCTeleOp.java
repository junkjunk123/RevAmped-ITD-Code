package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms;

import static org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.POCTeleOp.CycleState.BASKET_DEPO;
import static org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.POCTeleOp.CycleState.INTAKE;
import static org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.POCTeleOp.CycleState.SPEC_DEPO;
import static org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.POCTeleOp.CycleState.SPEC_INTAKE;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Depo.Depo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.Intake;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeWristServo;

import java.util.List;

import revAmped.components.Architecture.TeleOpStateHandler;
import revAmped.components.CommandScheduler.Command;
import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayChain;
import revAmped.components.GamepadDevices.RevAmpedGamepad;
import revAmped.components.MathUtil.FiniteFieldVector;
import revAmped.components.MathUtil.Vector;
import revAmped.components.Misc.Globals;

@TeleOp(name = "POCTeleOp", group = "OffSeason")
public class POCTeleOp extends ITDRevAmpedOpMode {
    public Robot robot;
    private RevAmpedGamepad gamepad_1;
    private RevAmpedGamepad gamepad_2;
    private boolean specMode = true;
    public TeleOpStateHandler<CycleState> tsh;
    
    public enum CycleState implements TeleOpStateHandler.State {
        NEUTRAL(Intake.IntakeState.NEUTRAL_HIGHER, Depo.DepoState.TRANSFER, new Vector(0)),
        INTAKE(Intake.IntakeState.INTAKE, Depo.DepoState.TRANSFER, new Vector()),
        BASKET_DEPO(Intake.IntakeState.NEUTRAL_HIGHER, Depo.DepoState.BASKET_DEPO, new Vector(0, 1, 0, 0, 0)),
        SPEC_INTAKE(Intake.IntakeState.NEUTRAL_HIGHER, Depo.DepoState.SPEC_INTAKE, new Vector(1, 1, 0, 1, 1)),
        SPEC_DEPO(Intake.IntakeState.NEUTRAL_HIGHER, Depo.DepoState.SPEC_DEPO, new Vector(1, 1, 0, 1, 1));

        CycleState(Intake.IntakeState intakeState, Depo.DepoState depoState, Vector transitionVector) {
            this.intakeState = intakeState;
            this.depoState = depoState;
            this.transitionVector = new FiniteFieldVector<>(FiniteFieldVector.binaryVector(), transitionVector.values()) ;
        }
        
        private final FiniteFieldVector<FiniteFieldVector.BinaryVector> transitionVector;
        private final Intake.IntakeState intakeState;
        private final Depo.DepoState depoState;
        
        @Override
        public List<Enum<?>> componentStates() {
            return List.of(intakeState, depoState);
        }

        @Override
        public FiniteFieldVector<FiniteFieldVector.BinaryVector> getTransitionVector() {
            return transitionVector;
        }
    }

    @Override
    public void RevAmpedInit() {
        robot = new Robot(this, Globals.AllianceColor.None);
        gamepad_1 = new RevAmpedGamepad(gamepad1);
        gamepad_2 = new RevAmpedGamepad(gamepad2);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        tsh = new TeleOpStateHandler<>(CycleState.NEUTRAL, scheduler);

        new DelayChain("transfer",
                new Command(() -> {
                    robot.depo.setCurrentState(Depo.DepoState.TRANSFER);
                    robot.hslides.retract();
                }),
                new Delay(
                        () -> robot.hslides.getCurrentPosition() < HslideMotor.HALF_EXTENSION,
                        () -> robot.intake.setCurrentState(Intake.IntakeState.TRANSFER)
                ),
                new DelayChain(
                        new Delay(
                                () -> robot.hslides.getCurrentState() == HslideMotor.HslideMotorState.IN,
                                () -> robot.depoClaw().open()
                        ),
                        new Delay(
                                200,
                                () -> robot.intakeClaw().open()
                        ),
                        new Delay(
                                400,
                                () -> robot.intake.setCurrentState(Intake.IntakeState.NEUTRAL_HIGHER)
                        )
                )
        );
    }

    @Override
    public void RevAmpedLoop() {
        robot.drivetrain.arcadeDrive(gamepad_1, false, robot.intakeArm().getCurrentState() == IntakeArmServo.ArmState.NEUTRAL_LOWER && tsh.currentState() == INTAKE);

        if (gamepad_2.dpad_down.isPress()) {
            robot.toggleAllianceColor();
        }

        if (gamepad_2.dpad_up.isPress()) {
            specMode = !specMode;
        }

        if (gamepad_1.right_bumper.isPress()) {
            tsh.runTransition(c -> {
                if (tsh.currentState() == SPEC_DEPO) specDepoToSpecIntake();
                int targetPos = robot.hslides.getTargetPosition() < HslideMotor.HALF_EXTENSION ? HslideMotor.FULL_EXTENSION/2 : HslideMotor.FULL_EXTENSION;
                robot.hslides.setCurrentState(HslideMotor.HslideMotorState.OUT, targetPos);
                robot.intake.setCurrentState(Intake.IntakeState.NEUTRAL_LOWER);
            }, INTAKE);
        }

        if (gamepad_1.left_bumper.isPress()) {
            tsh.runTransition(c -> {
                if (tsh.currentState() == SPEC_DEPO) specDepoToSpecIntake();
                robot.hslides.setCurrentState(HslideMotor.HslideMotorState.OUT);
                robot.intake.setCurrentState(Intake.IntakeState.NEUTRAL_LOWER);
            }, INTAKE);
        }

        if (Math.abs(gamepad_2.left_stick_y) > 0.3f) {
            tsh.runTransition(c -> robot.hslides.finetune((int) (30 * -gamepad_2.left_stick_y)), INTAKE);
        }

        if (Math.abs(gamepad_2.right_stick_y) > 0.3f) {
            tsh.runTransition(c -> robot.vslides.finetune((int) (30 * -gamepad_2.left_stick_y)), BASKET_DEPO);
        }

        if (gamepad_1.y.isPress()) {
            if (tsh.currentState() == BASKET_DEPO) {
                tsh.runTransition(c -> {
                    robot.depo.setCurrentState(Depo.DepoState.TRANSFER);
                    robot.vslides.retract();
                }, CycleState.NEUTRAL);
            } else {
                tsh.runTransition(c -> scheduler.run("transfer"), CycleState.NEUTRAL);
            }
        }

        if (gamepad_1.a.isPress()) {
            switch (tsh.currentState()) {
                case SPEC_INTAKE -> {
                    if (!specMode) {
                        if (robot.intakeClaw().getCurrentState() == IntakeClawServo.ClawState.CLOSE)
                            robot.intakeClaw().open();
                        else robot.depoClaw().close();
                    } else {
                        robot.intakeClaw().open();
                        robot.depoClaw().close();
                    }
                }
                case INTAKE -> tsh.runTransition(c -> {
                    robot.intake.setCurrentState(Intake.IntakeState.INTAKE);
                    scheduler.add(new Delay(200, robot.intake::clawGrabWithoutColorSensor));
                }, CycleState.NEUTRAL);
                case BASKET_DEPO, SPEC_DEPO -> robot.depoClaw().open();
            }
        }

        if (tsh.currentState() == INTAKE) {
            if (gamepad_1.dpad_right.isPress()) robot.intakeWrist().setCurrentState(IntakeWristServo.WristState.INTAKE_45);
            else if (gamepad_1.dpad_down.isPress()) robot.intakeWrist().setCurrentState(IntakeWristServo.WristState.INTAKE_PERP);
            else if (gamepad_1.dpad_left.isPress()) robot.intakeWrist().setCurrentState(IntakeWristServo.WristState.INTAKE_135);
            else if (gamepad_1.dpad_up.isPress()) robot.intakeWrist().setCurrentState(IntakeWristServo.WristState.INTAKE);
        } else if (gamepad_1.dpad_up.isPress()) {
            tsh.runTransition(c -> {
                robot.vslides.setCurrentState(VslideMotor.VslideMotorState.BASKET);
                robot.depo.setCurrentState(Depo.DepoState.BASKET_DEPO);
            }, BASKET_DEPO);
        } else if (gamepad_1.dpad_right.isPress()) {
            tsh.runTransition(c -> {
                robot.vslides.setCurrentState(VslideMotor.VslideMotorState.SPEC, VslideMotor.VSLIDE_LOW_BASKET_DEPO);
                robot.depo.setCurrentState(Depo.DepoState.BASKET_DEPO);
            }, BASKET_DEPO);
        } else if (gamepad_1.dpad_down.isPress()) {
            if (tsh.currentState() == CycleState.NEUTRAL) {
                tsh.runTransition(c -> {
                    if (specMode) {
                        scheduler.add(new Delay(150, () -> robot.vslides.setCurrentState(VslideMotor.VslideMotorState.SPEC)));
                        robot.depo.setCurrentState(Depo.DepoState.SPEC_INTAKE);
                    }

                    robot.hslides.retract();
                    scheduler.add(new Delay(() -> robot.hslides.getCurrentPosition() < HslideMotor.HALF_EXTENSION, () -> robot.intake.setCurrentState(Intake.IntakeState.DROP_TO_HUMAN_PLAYER)));
                }, SPEC_INTAKE);
            } else if (tsh.currentState() == SPEC_DEPO) {
                tsh.runTransition(c -> this.specDepoToSpecIntake(), SPEC_INTAKE);
            }
        } else if (gamepad_1.dpad_left.isPress()) {
            tsh.runTransition(c -> {
                scheduler.add(new Delay(200, () -> robot.vslides.setCurrentState(VslideMotor.VslideMotorState.SPEC, VslideMotor.VSLIDE_SPEC_DEPO)));
                robot.depo.setCurrentState(Depo.DepoState.SPEC_DEPO);
            }, SPEC_DEPO);
        }
    }

    @Override
    public void update() {
        robot.update();
        gamepad_1.update();
        gamepad_2.update();
        telemetry.update();
    }

    @Override
    public Robot.OpModeType getOpModeType() {
        return Robot.OpModeType.TELEOP;
    }

    private void specDepoToSpecIntake() {
        robot.vslides.setCurrentState(VslideMotor.VslideMotorState.SPEC);
        robot.depo.setCurrentState(Depo.DepoState.SPEC_INTAKE);
    }
}
