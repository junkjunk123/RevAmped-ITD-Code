package revAmped.components.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwSwitch2;
import revAmped.components.ITDMechanisms.Intake.Intake;
import revAmped.purepursuit.util.Range;

public class vSlideMotor {
    public final HwMotor bottomMotor;
    public final HwMotor topMotor;
    //public volatile int targetPosition = 0;
    private VslideRetract retraction;
    public int currentPos = -1;
    private boolean useLimitSwitch = false;
    private Runnable action;

    public vSlideMotor(OpMode op, HardwareMap hardwareMap, String idBottom, String idTop, DcMotorSimple.Direction directionBottom, DcMotorSimple.Direction directionTop) {
        HwMotor bottomMotor = null;
        try {
            bottomMotor = new HwMotor(hardwareMap, idBottom, directionBottom);
        } catch (Exception e) {
            RobotLog.e("missing: vslideMotorBottom" + e.getMessage());
            op.telemetry.addLine("missing: vslideMotorBottom");
        }
        this.bottomMotor = bottomMotor;

        HwMotor topMotor = null;
        try {
            topMotor = new HwMotor(hardwareMap, idTop, directionTop);
        } catch (Exception e) {
            RobotLog.e("missing: vslideMotorTop" + e.getMessage());
            op.telemetry.addLine("missing: vslideMotorTop");
        }
        this.topMotor = topMotor;

        retraction = new VslideRetract(topMotor, bottomMotor);
        action = null;
    }

    public void runToPosition(int position) {
        bottomMotor.runToPosition(position);
        topMotor.runToPosition(position);
        //targetPosition = position;
        retraction.setRunning(false);
    }

    public void finetune(int change) {
        retraction.setRunning(false);
        int newPos = (topMotor.getTargetPosition() + bottomMotor.getTargetPosition())/2+change;
        newPos = Range.clip(newPos, 0, ITDConstants.VSLIDE_MAX);
        runToPosition(newPos);
    }

    public void retract() {
        retraction.setHighPosition(getAveragedPosition());
        //targetPosition = 0;
        retraction.setRunning(true);
        useLimitSwitch = true;
    }

    public void retract(Runnable action) {
        retract();
        this.action = action;
    }

    public int getAveragedPosition() {
        if (currentPos == -1) {
            currentPos = (bottomMotor.getCurrentPosition() + topMotor.getCurrentPosition())/2;
        }

        return currentPos;
    }

    public int getTargetPosition() {
        return (topMotor.getTargetPosition() + bottomMotor.getTargetPosition())/2;
        //return targetPosition;
    }

    public void stop() {
        bottomMotor.setPowerFaster(0f);
        topMotor.setPowerFaster(0f);
        retraction.setRunning(false);
    }

    public void update(HwSwitch2 vSwitch) {
        currentPos = -1;
        bottomMotor.update();
        topMotor.update();

        if (retraction.isRunning()) {
            retraction.update(currentPos, vSwitch);
        }

        if (useLimitSwitch) {
            if (vSwitch.isTouch()) {
                resetPosition();
                stop();
                useLimitSwitch = false;

                if (action != null) {
                    action.run();
                    action = null;
                }
            }
        }
    }

    private boolean isRetracting() {
        return retraction.isRunning();
    }

    public void resetPosition() {
        bottomMotor.resetPosition();
        topMotor.resetPosition();
    }
}
