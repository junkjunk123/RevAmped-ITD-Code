package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwSlide;
import revAmped.components.Hardware.HwSwitch;
import revAmped.purepursuit.util.Range;

public class vSlideMotor {
    public final HwSlide bottomMotor;
    public final HwSlide topMotor;
    private int startPos = -1;
    private HwSwitch limitSwitch;

    public enum VSlideState {
        OUT,
        RETRACTION,
        IN
    }
    private VSlideState currentState = VSlideState.IN;

    public vSlideMotor(OpMode op, HardwareMap hardwareMap, String idBottom, String idTop, DcMotorSimple.Direction directionBottom, DcMotorSimple.Direction directionTop) {
        HwSlide bottomMotor = null;
        try {
            bottomMotor = new HwSlide(hardwareMap, idBottom, directionBottom);
        } catch (Exception e) {
            RobotLog.e("missing: vslideMotorBottom" + e.getMessage());
            op.telemetry.addLine("missing: vslideMotorBottom");
        }
        this.bottomMotor = bottomMotor;

        HwSlide topMotor = null;
        try {
            topMotor = new HwSlide(hardwareMap, idTop, directionTop);
        } catch (Exception e) {
            RobotLog.e("missing: vslideMotorTop" + e.getMessage());
            op.telemetry.addLine("missing: vslideMotorTop");
        }
        this.topMotor = topMotor;
    }

    public vSlideMotor(HwSlide bottomMotor, HwSlide topMotor, HwSwitch limitSwitch) {
        this.bottomMotor = bottomMotor;
        this.topMotor = topMotor;
        this.limitSwitch = limitSwitch;
    }

    public void runToPosition(int position) {
        position = Range.clip(position, 0, ITDConstants.VSLIDE_MAX);
        bottomMotor.runToPosition(position);
        topMotor.runToPosition(position);

        if (position > 0) {
            currentState = VSlideState.OUT;
        }
    }

    public void finetune(int change) {
        change = change / 2;
        change = 3 * change / 5;
        int newPos = (topMotor.getTargetPosition() + bottomMotor.getTargetPosition()) / 2 + change;
        runToPosition(newPos);
    }

    public void retract() {
        currentState = VSlideState.RETRACTION;
        startPos = getAveragedPosition();
        topMotor.retract(() -> -0.4f - (float) (Math.abs(startPos - getAveragedPosition())) * 0.25f / (float) startPos, () -> currentState = VSlideState.IN);
        bottomMotor.retract(() -> -0.4f - (float) (Math.abs(startPos - getAveragedPosition())) * 0.25f / (float) startPos);
    }

    public void retract(Runnable action) {
        startPos = getAveragedPosition();
        currentState = VSlideState.RETRACTION;
        topMotor.retract(() -> Range.clip(-0.4f - (float) (Math.abs(startPos - getAveragedPosition())) * 0.25f / (float) startPos, -0.6f, -0.4f), () -> {action.run(); currentState = VSlideState.IN;});
        bottomMotor.retract(() -> Range.clip(-0.4f - (float) (Math.abs(startPos - getAveragedPosition())) * 0.25f / (float) startPos, -0.6f, -0.4f));
    }

    public int getAveragedPosition() {
        return (topMotor.getCurrentPosition() + bottomMotor.getCurrentPosition()) / 2;
    }

    public int getTargetPosition() {
        return (topMotor.getTargetPosition() + bottomMotor.getTargetPosition()) / 2;
    }

    public void stop() {
        bottomMotor.stop();
        topMotor.stop();
    }

    public void update() {
        bottomMotor.update();
        topMotor.update();
    }

    public void resetPosition() {
        bottomMotor.resetPosition();
        topMotor.resetPosition();
        startPos = -1;
    }

    public void vslideInit() {
        if (!limitSwitch.isTouch()) {
            retract();
        }
    }

    public VSlideState getCurrentState() {
        return currentState;
    }
}
