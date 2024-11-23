package revAmped.components.Hardware;

import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import revAmped.components.MathUtil.FloatSupplier;

public class HwMotorWithEncoders extends HwDevice {
    protected final DcMotorEx slides;
    private float power = 0;
    private int currentPos = -1;
    private int encoderBase = 0;

    public HwMotorWithEncoders(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction) {
        super(id);
        slides = hardwareMap.get(DcMotorEx.class, id);
        slides.setDirection(direction);
        slides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setPower(float power) {
        slides.setPower(power);
        this.power = power;
    }

    public void stop() {
        setPower(0f);
    }

    public float getPower() {
        return power;
    }

    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        slides.setZeroPowerBehavior(behavior);
    }

    /**
     * @return motor encoder value
     */
    public int getCurrentPosition() {
        if (currentPos == -1) {
            currentPos = slides.getCurrentPosition() - encoderBase;
        }

        return currentPos;
    }

    /**
     * reset the motor encoder value
     */
    public void resetPosition() {
        encoderBase = slides.getCurrentPosition();
    }

    /**
     * set the motor runMode
     * @param runMode motor mode
     */
    public void setMode(DcMotor.RunMode runMode) {
        slides.setMode(runMode);
    }

    /**
     * get the motor run mode
     * @return run mode of motor
     */
    public DcMotor.RunMode getMode() {
        return slides.getMode();
    }

    public double getVelocity() {
        return slides.getVelocity();
    }

    public double getAngularVelocity(AngleUnit unit) {
        return slides.getVelocity(unit);
    }

    public boolean isBusy() {
        return slides.isBusy();
    }

    @Override
    public void update() {
        currentPos = -1;
    }
}
