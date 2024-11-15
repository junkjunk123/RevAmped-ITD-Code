package revAmped.components.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import revAmped.components.Hardware.HwDevice;
import revAmped.components.Hardware.HwMotor;

public class hSlideMotor extends HwDevice {
    public final HwMotor motor;
    //private volatile int targetPosition = 0;

    public hSlideMotor(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction) {
        super(id);
        motor = new HwMotor(hardwareMap, id, direction);
        resetPosition();
    }

    public void runToPosition(int position) {
        motor.runToPosition(position);
        //targetPosition = position;
    }

    public void retract() {
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPowerFaster(-1f);
        //targetPosition = 0;
    }

    public DcMotor.RunMode getMode() {
        return motor.getMode();
    }

    public void setMode(DcMotor.RunMode mode) {
        motor.setMode(mode);
    }

    public float getPower() {
        return motor.getPowerFaster();
    }

    //public float getTargetPosition() {
        //return targetPosition;
    //}

    public float getCurrentPosition() {
        return motor.getCurrentPosition();
    }

    public void stop() {
        motor.setPower(0f);
    }

    public void resetPosition() {
        motor.resetPosition();
    }
}
