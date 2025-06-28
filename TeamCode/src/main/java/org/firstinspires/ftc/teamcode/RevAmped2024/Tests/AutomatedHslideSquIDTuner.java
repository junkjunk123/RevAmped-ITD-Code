package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDRevAmpedOpMode;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.Hardware.HwSlide;
import revAmped.components.Hardware.HwSwitch;
import revAmped.components.MathUtil.SquIDController;

@Disabled
@Config
@Autonomous(name = "AutomaticSquIDTuner",group = "Tuner")
public class AutomatedHslideSquIDTuner extends ITDRevAmpedOpMode {
    private HwSlide hslides;
    private HwSwitch hswitch;
    private SquIDController controller;
    public static int deadZoneTolerance = 2;
    private float P = 0f, L = 0.1f, F = 0f;
    public int targetPosition = 323;
    private ElapsedTime timer = new ElapsedTime();
    private ElapsedTime timeToTarget = new ElapsedTime();

    public enum State {
        L_TUNING,
        STOP,
        P_TUNING
    }
    private State currentState = State.L_TUNING;
    public int currentPos = 0;
    private int previousPos = 0;
    private double deltaTime = 0;
    private boolean L_done = false;
    private boolean P_done = false;
    private boolean retraction = true;

    @Override
    public RobotRevampedITD.OpModeType getOpModeType() {
        return RobotRevampedITD.OpModeType.TELEOP_TEST;
    }

    @Override
    public void RevAmpedInit() {
        timer.reset();
        hswitch = new HwSwitch(hardwareMap, "hswitch", true, true);
        hslides = new HwSlide(hardwareMap, "hslides", DcMotorSimple.Direction.FORWARD, hswitch);
        //hslides.retract(1f);
        controller = new SquIDController(P, L, F, 5);
        hslides.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        controller.runToPosition(targetPosition, deadZoneTolerance);
    }

    @Override
    public void RevAmpedLoop() {
        switch (currentState) {
            case L_TUNING:
                if (L >= 0.2) {
                    L_done = true;
                    currentState = State.P_TUNING;
                    startTuningP();
                }

                currentState = State.STOP;
                L += 0.03f;
                timeToTarget.reset();
                scheduler.add(new Delay(() -> currentPos - targetPosition/20 < 5, () -> {
                    if (!L_done) {
                        if (timeToTarget.milliseconds() < (double) targetPosition / 20 * 1000) {
                            hslides.retract(0.8f, () -> {
                                currentState = State.P_TUNING;
                                startTuningP();
                                L_done = true;
                            });
                        } else {
                            hslides.retract(0.8f, () -> currentState = State.L_TUNING);
                        }
                    }
                }));

                break;
            case P_TUNING:
                currentState = State.STOP;
                scheduler.add(new Delay(() -> getFirstDerivative() < 0, () -> {
                   if (controller.isDeadZoned() || (currentPos >= targetPosition - deadZoneTolerance && currentPos <= targetPosition + 3*deadZoneTolerance)) {
                       RobotLog.ww("Constants","P: " + P + " L: " + L);
                       controller.updateConstants(0,0,0);
                       hslides.retract(1f);
                       currentState = State.STOP;
                       P_done = true;
                       idle();
                   } else {
                       hslides.retract(1f, () -> {currentState = State.P_TUNING; P -= 0.05f;});
                   }
                }));

                break;
            case STOP:
                if (timeToTarget.milliseconds() > 5000 && !L_done) {
                    currentState = State.L_TUNING;
                    L+=0.04f;
                }
        }
    }

    @Override
    public void update() {
        if (hswitch.isTouch()) {
            retraction = true;
            hslides.resetPosition();
        }

        hslides.update();
        controller.updateConstants(P, L, F);
        previousPos = currentPos;
        currentPos = hslides.getCurrentPosition();
        deltaTime = timer.milliseconds() + 0.0001;

        if (!retraction) {
            hslides.motor.setPower(controller.run(currentPos));
        }

        telemetry.addData("P",P);
        telemetry.addData("L",L);
        telemetry.addData("pos",currentPos);
        telemetry.addData("L_Done", L_done);
        telemetry.addData("P_Done",P_done);
        telemetry.addData("isRetracting",hslides.isRetracting());
        telemetry.addData("controller",controller.run(currentPos));
        telemetry.addData("hslides",hslides.motor.getPower());
        telemetry.update();
    }

    private double getFirstDerivative() {
        return (currentPos - previousPos)/deltaTime;
    }

    private void startTuningP() {
        P = (1.4f - L) / (float) Math.sqrt(targetPosition);
    }

    private void retract() {
        hslides.retract(0.8f);
        retraction = true;
    }
}
