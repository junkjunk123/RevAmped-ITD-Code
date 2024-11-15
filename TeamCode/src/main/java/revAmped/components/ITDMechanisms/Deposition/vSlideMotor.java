package revAmped.components.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwSwitch2;
import revAmped.purepursuit.util.Range;

public class vSlideMotor {
    public final HwMotor bottomMotor;
    public final HwMotor topMotor;
    //public volatile int targetPosition = 0;
    private VslideRetract retraction;
    public boolean useLimitSwitch;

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

        retraction = new VslideRetract();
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

    public int getAveragedPosition() {
        return (bottomMotor.getCurrentPosition() + topMotor.getCurrentPosition())/2;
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

    public void update(HwSwitch2 hwSwitch) {
        bottomMotor.update();
        topMotor.update();

        if (useLimitSwitch) {
            if (hwSwitch.isTouch()) {
                resetPosition();
                stop();
                useLimitSwitch = false;
            }

            if (retraction.isRunning()) {
                float power = retraction.calcPower(getAveragedPosition(), 0.75f);
                bottomMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                topMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                bottomMotor.setPower(power);
                topMotor.setPower(power);
            }
        }
    }

    public void resetPosition() {
        bottomMotor.resetPosition();
        topMotor.resetPosition();
    }
}
