package revAmped.components.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import revAmped.components.Hardware.HwMotor;

public class vSlideMotor {
    public final HwMotor bottomMotor;
    public final HwMotor topMotor;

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
    }

    public void runToPosition(int position) {
        bottomMotor.runToPosition(position);
        topMotor.runToPosition(position);
    }

    public void retract() {
        bottomMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        topMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bottomMotor.setPowerFaster(-1f);
        topMotor.setPowerFaster(-1f);
    }

    public int getAveragedPosition() {
        return (bottomMotor.getCurrentPosition() + topMotor.getCurrentPosition())/2;
    }

    public int getTargetPosition() {
        return (bottomMotor.getTargetPosition() + topMotor.getTargetPosition())/2;
    }

    public void setPower(float power) {
        bottomMotor.setPowerFaster(power);
        topMotor.setPowerFaster(power);
    }

    public void update() {
        bottomMotor.update();
        topMotor.update();
    }
}
