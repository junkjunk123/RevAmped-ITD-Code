package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwSlide;
import revAmped.components.Hardware.HwSwitch;
import revAmped.components.MathUtil.CustomSquIDConstants;
import revAmped.components.MathUtil.SquIDController;
import revAmped.purepursuit.util.Range;

public class vSlideMotor {
    public final HwSlide bottomMotor;
    public final HwSlide topMotor;
    private int startPos = -1;
    private HwSwitch limitSwitch;

    public enum SlideState {
        UP,
        DOWN,
        RETRACT
    }
    private SlideState currentState = SlideState.DOWN;
    private boolean useSquID = false;
    private CustomSquIDConstants constants = new CustomSquIDConstants(0,0,0);
    private SquIDController controller = new SquIDController(constants, 15, 0, () -> currentState == SlideState.DOWN);
    private int targetPosition = 0;
    private boolean squIDNeeded = false;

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

        if (position != 0) {
            currentState = SlideState.UP;
        }

        targetPosition = position;
        squIDNeeded = false;
    }

    public void runToPosition(int position, boolean useSquID) {
        position = Range.clip(position, 0, ITDConstants.VSLIDE_MAX);

        if (position != 0) {
            currentState = SlideState.UP;
        }

        if (!useSquID || position < 600) {
            bottomMotor.runToPosition(position);
            topMotor.runToPosition(position);
            squIDNeeded = false;
        } else {
            controller.runToPosition(position, 20);
            squIDNeeded = true;
        }

        targetPosition = position;
    }

    public void finetune(int change) {
        change = change/2;
        change = 3*change/5;
        int newPos = getTargetPosition()+change;
        runToPosition(newPos);
    }

    public void retract() {
        currentState = SlideState.RETRACT;
        squIDNeeded = false;
        targetPosition = 0;
        startPos = getAveragedPosition();
        topMotor.retract(() -> - 0.4f - (float) (Math.abs(startPos-getAveragedPosition())) * 0.25f / (float) startPos, () -> currentState = SlideState.DOWN);
        bottomMotor.retract(() -> - 0.4f - (float) (Math.abs(startPos-getAveragedPosition())) * 0.25f / (float) startPos);
    }

    public void retract(Runnable action) {
        currentState = SlideState.RETRACT;
        squIDNeeded = false;
        targetPosition = 0;
        startPos = getAveragedPosition();
        topMotor.retract(() -> Range.clip(- 0.4f - (float) (Math.abs(startPos-getAveragedPosition())) * 0.25f / (float) startPos, -0.6f, -0.4f), () -> {action.run(); currentState = SlideState.DOWN;});
        bottomMotor.retract(() -> Range.clip(- 0.4f - (float) (Math.abs(startPos-getAveragedPosition())) * 0.25f / (float) startPos, -0.6f, -0.4f));
    }

    public int getAveragedPosition() {
        return topMotor.getCurrentPosition();
    }

    public int getTargetPosition() {
        return targetPosition;
    }

    public void stop() {
        bottomMotor.stop();
        topMotor.stop();
    }

    public void update() {
        bottomMotor.update();
        topMotor.update();

        if (useSquID && currentState == SlideState.UP && squIDNeeded) {
            setPower(controller.run(getAveragedPosition(), true));
        }
    }

    public void resetPosition() {
        bottomMotor.resetPosition();
        topMotor.resetPosition();
        startPos = -1;
    }

    public void vslideInit() {
        vslideInit(false);
    }

    public void vslideInit(boolean useSquID) {
        if (!limitSwitch.isTouch()) {
            retract();
        }
        this.useSquID = useSquID;
    }

    public SlideState getCurrentState() {
        return currentState;
    }

    public void setUseSquID(boolean useSquID) {
        this.useSquID = useSquID;
    }

    public void setPower(double power) {
        bottomMotor.setPower(power);
        topMotor.setPower(power);
    }
}
