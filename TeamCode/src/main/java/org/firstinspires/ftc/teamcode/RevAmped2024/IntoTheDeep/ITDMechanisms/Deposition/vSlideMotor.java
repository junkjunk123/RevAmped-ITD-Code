package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.pedropathing.util.CustomPIDFCoefficients;
import com.pedropathing.util.PIDFController;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwSlide;
import revAmped.components.Hardware.HwSwitch;
import revAmped.util.Range;

public class vSlideMotor {
    public final HwSlide leftMotor;
    public final HwSlide rightMotor;
    private int startPos = -1;
    private HwSwitch limitSwitch;
    private PIDFController manualPIDF;

    public enum VSlideState {
        OUT,
        RETRACTION,
        IN
    }
    private VSlideState currentState = VSlideState.IN;

    public vSlideMotor(OpMode op, String idLeft, String idRight, DcMotorSimple.Direction directionLeft, DcMotorSimple.Direction directionRight) {
        HwSlide leftMotor = null;
        try {
            leftMotor = new HwSlide(op.hardwareMap, idLeft, directionLeft);
        } catch (Exception e) {
            RobotLog.e("missing: vslideMotorLeft" + e.getMessage());
            op.telemetry.addLine("missing: vslideMotorLeft");
        }
        this.leftMotor = leftMotor;

        HwSlide rightMotor = null;
        try {
            rightMotor = new HwSlide(op.hardwareMap, idRight, directionRight);
        } catch (Exception e) {
            RobotLog.e("missing: vslideMotorRight" + e.getMessage());
            op.telemetry.addLine("missing: vslideMotorRight");
        }
        this.rightMotor = rightMotor;
    }

    public vSlideMotor(OpMode op, String idLeft, String idRight, DcMotorSimple.Direction directionBottom, DcMotorSimple.Direction directionTop, HwSwitch limitSwitch) {
        HwSlide leftMotor = null;
        try {
            leftMotor = new HwSlide(op.hardwareMap, idLeft, directionBottom);
        } catch (Exception e) {
            RobotLog.e("missing: vslideMotorLeft" + e.getMessage());
            op.telemetry.addLine("missing: vslideMotorLeft");
        }
        this.leftMotor = leftMotor;

        HwSlide rightMotor = null;
        try {
            rightMotor = new HwSlide(op.hardwareMap, idRight, directionTop);
        } catch (Exception e) {
            RobotLog.e("missing: vslideMotorRight" + e.getMessage());
            op.telemetry.addLine("missing: vslideMotorRight");
        }
        this.rightMotor = rightMotor;
        this.limitSwitch = limitSwitch;
    }

    public vSlideMotor(HwSlide leftMotor, HwSlide rightMotor, HwSwitch limitSwitch) {
        this.leftMotor = leftMotor;
        this.rightMotor = rightMotor;
        this.limitSwitch = limitSwitch;
    }

    public vSlideMotor(HwSlide leftMotor, HwSlide rightMotor, HwSwitch limitSwitch, CustomPIDFCoefficients manualPIDF) {
        this.leftMotor = leftMotor;
        this.rightMotor = rightMotor;
        this.limitSwitch = limitSwitch;
        this.manualPIDF = new PIDFController(manualPIDF);
    }

    public void runToPosition(int position) {
        position = Range.clip(position, 0, ITDConstants.VSLIDE_MAX);

        if (manualPIDF == null) {
            leftMotor.runToPosition(position);
            rightMotor.runToPosition(position);
            return;
        }

        manualPIDF.reset();
        manualPIDF.setTargetPosition(position);
        setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        manualPIDF.updatePosition(getAveragedPosition());
        setPower(manualPIDF.runPIDF());

        if (position > 0) {
            currentState = VSlideState.OUT;
        }
    }

    public void setMode(DcMotor.RunMode runMode) {
        leftMotor.setMode(runMode);
        rightMotor.setMode(runMode);
    }

    public void setPower(double power) {
        leftMotor.setPower(power);
        rightMotor.setPower(power);
    }

    public void runToPosition(int position, boolean usePIDF) {
        position = Range.clip(position, 0, ITDConstants.VSLIDE_MAX);
        if (position > 0) {
            currentState = VSlideState.OUT;
            leftMotor.runToPosition(position, usePIDF);
            rightMotor.runToPosition(position, usePIDF);
        }
    }

    public void finetune(int change) {
        change = change / 2;
        change = 3 * change / 5;
        int newPos = (rightMotor.getTargetPosition() + leftMotor.getTargetPosition()) / 2 + change;
        runToPosition(newPos);
    }

    public void retract() {
        currentState = VSlideState.RETRACTION;
        startPos = getAveragedPosition();
        rightMotor.retract(() -> -0.4f - (float) (Math.abs(startPos - getAveragedPosition())) * 0.25f / (float) startPos, () -> currentState = VSlideState.IN);
        leftMotor.retract(() -> -0.4f - (float) (Math.abs(startPos - getAveragedPosition())) * 0.25f / (float) startPos);
    }

    public void retract(Runnable action) {
        startPos = getAveragedPosition();
        currentState = VSlideState.RETRACTION;
        rightMotor.retract(() -> Range.clip(-0.4f - (float) (Math.abs(startPos - getAveragedPosition())) * 0.25f / (float) startPos, -0.6f, -0.4f), () -> {action.run(); currentState = VSlideState.IN;});
        leftMotor.retract(() -> Range.clip(-0.4f - (float) (Math.abs(startPos - getAveragedPosition())) * 0.25f / (float) startPos, -0.6f, -0.4f));
    }

    public void retractFullPower() {
        currentState = VSlideState.RETRACTION;
        startPos = getAveragedPosition();
        rightMotor.retract(-1, () -> currentState = VSlideState.IN);
        leftMotor.retract(-1);
    }

    public int getAveragedPosition() {
        return (rightMotor.getCurrentPosition() + leftMotor.getCurrentPosition()) / 2;
    }

    public int getTargetPosition() {
        return (rightMotor.getTargetPosition() + leftMotor.getTargetPosition()) / 2;
    }

    public void stop() {
        leftMotor.stop();
        rightMotor.stop();
    }

    public void update() {
        leftMotor.update();
        rightMotor.update();

        if (currentState == VSlideState.OUT && getTargetPosition() != 0) {
            manualPIDF.updatePosition(getAveragedPosition());
            setPower(manualPIDF.runPIDF());
        }
    }

    public void resetPosition() {
        leftMotor.resetPosition();
        rightMotor.resetPosition();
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

    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior zeroPowerBehavior) {
        leftMotor.setZeroPowerBehavior(zeroPowerBehavior);
        rightMotor.setZeroPowerBehavior(zeroPowerBehavior);
    }
}
