package revAmped.components.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import revAmped.components.Hardware.HwDevice;
import revAmped.components.Hardware.HwMotor;

public class hSlideMotor extends HwDevice {
    public final HwMotor motor;
    private int currentPos = -1;
    private hSlideRetract retraction;
    //private volatile int targetPosition = 0;

    public hSlideMotor(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction) {
        super(id);
        motor = new HwMotor(hardwareMap, id, direction);
        retraction = new hSlideRetract(motor);
        motor.resetPosition();
    }

    public void runToPosition(int position) {
        motor.setTargetPosition(position);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor.setPower(1f);
        //targetPosition = position;
    }

    public void retract() {
        retraction.setRunning(true);
        //motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //motor.setPowerFaster(-0.5f);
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

    public int getCurrentPosition() {
        if (currentPos == -1) {
            currentPos = motor.getCurrentPosition();
        }

        return currentPos;
    }

    public void stop() {
        motor.setPower(0f);
        retraction.setRunning(false);
    }

    public void resetPosition() {
        motor.resetPosition();
        retraction.setRunning(false);
    }

    @Override
    public void update() {
        currentPos = -1;

        if (retraction.isRunning()) {
            retraction.update(currentPos);
        }
    }
}
