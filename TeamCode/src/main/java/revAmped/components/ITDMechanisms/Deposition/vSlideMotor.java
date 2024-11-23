package revAmped.components.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwSlides;
import revAmped.components.Hardware.HwSwitch;
import revAmped.purepursuit.util.Range;

public class vSlideMotor {
    public final HwSlides bottomMotor;
    public final HwSlides topMotor;
    private int startPos = -1;

    public vSlideMotor(OpMode op, HardwareMap hardwareMap, String idBottom, String idTop, DcMotorSimple.Direction directionBottom, DcMotorSimple.Direction directionTop) {
        HwSlides bottomMotor = null;
        try {
            bottomMotor = new HwSlides(hardwareMap, idBottom, directionBottom);
        } catch (Exception e) {
            RobotLog.e("missing: vslideMotorBottom" + e.getMessage());
            op.telemetry.addLine("missing: vslideMotorBottom");
        }
        this.bottomMotor = bottomMotor;

        HwSlides topMotor = null;
        try {
            topMotor = new HwSlides(hardwareMap, idTop, directionTop);
        } catch (Exception e) {
            RobotLog.e("missing: vslideMotorTop" + e.getMessage());
            op.telemetry.addLine("missing: vslideMotorTop");
        }
        this.topMotor = topMotor;
    }

    public vSlideMotor(OpMode op, HardwareMap hardwareMap, String idBottom, String idTop, DcMotorSimple.Direction directionBottom, DcMotorSimple.Direction directionTop, HwSwitch limitSwitch) {
        HwSlides bottomMotor = null;
        try {
            bottomMotor = new HwSlides(hardwareMap, idBottom, directionBottom, limitSwitch);
        } catch (Exception e) {
            RobotLog.e("missing: vslideMotorBottom" + e.getMessage());
            op.telemetry.addLine("missing: vslideMotorBottom");
        }
        this.bottomMotor = bottomMotor;

        HwSlides topMotor = null;
        try {
            topMotor = new HwSlides(hardwareMap, idTop, directionTop, limitSwitch);
        } catch (Exception e) {
            RobotLog.e("missing: vslideMotorTop" + e.getMessage());
            op.telemetry.addLine("missing: vslideMotorTop");
        }
        this.topMotor = topMotor;


    }

    public void runToPosition(int position) {
        bottomMotor.runToPosition(position);
        topMotor.runToPosition(position);
    }

    public void finetune(int change) {
        int newPos = (topMotor.getTargetPosition() + bottomMotor.getTargetPosition())/2+change;
        newPos = Range.clip(newPos, 0, ITDConstants.VSLIDE_MAX);
        runToPosition(newPos);
    }

    public void retract() {
        startPos = getAveragedPosition();
        topMotor.retract(() -> - 0.4f - (float) (Math.abs(startPos-getAveragedPosition())) * 0.25f / (float) startPos);
        bottomMotor.retract(() -> - 0.4f - (float) (Math.abs(startPos-getAveragedPosition())) * 0.25f / (float) startPos);
    }

    public void retract(Runnable action) {
        startPos = getAveragedPosition();
        topMotor.retract(() -> Range.clip(- 0.4f - (float) (Math.abs(startPos-getAveragedPosition())) * 0.25f / (float) startPos, -0.6f, -0.4f), action);
        bottomMotor.retract(() -> Range.clip(- 0.4f - (float) (Math.abs(startPos-getAveragedPosition())) * 0.25f / (float) startPos, -0.6f, -0.4f), action);
    }

    public int getAveragedPosition() {
        return (topMotor.getCurrentPosition() + bottomMotor.getCurrentPosition())/2;
    }

    public int getTargetPosition() {
        return (topMotor.getTargetPosition() + bottomMotor.getTargetPosition())/2;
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
}
