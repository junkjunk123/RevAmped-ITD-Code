package revAmped.components.Hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Supplier;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class HwSlide extends HwDevice {
    public final DcMotorEx slides;
    protected final HwSwitch limitSwitch;
    private float power = 0;
    private int currentPos = -1;
    protected final HwSlideRetract retraction;
    private int encoderBase = 0;
    private int targetPosition = 0;

    public HwSlide(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, HwSwitch limitSwitch) {
        super(id);
        slides = hardwareMap.get(DcMotorEx.class, id);
        slides.setDirection(direction);
        slides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        setTargetPosition(0);
        this.limitSwitch = limitSwitch;
        retraction = new HwSlideRetract(slides, limitSwitch);
    }

    public HwSlide(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction) {
        super(id);
        slides = hardwareMap.get(DcMotorEx.class, id);
        setTargetPosition(0);
        slides.setDirection(direction);
        slides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        limitSwitch = null;
        retraction = null;
    }

    public void setPower(float power) {
        if (Math.abs(this.power - power) >= 0.01) {
            slides.setPower(power);
            this.power = power;
        }
    }
    public void setPower(double power) {
        if (Math.abs(this.power - power) >= 0.01) {
            slides.setPower(power);
            this.power = (float) power;
        }
    }


    public void stop() {
        setPower(0f);

        if (retraction != null) {
            retraction.stop();
        }
    }

    public void runToPosition(int position) {
        if (retraction != null) {
            retraction.stop();
        }

        setTargetPosition(position);
        setMode(DcMotor.RunMode.RUN_TO_POSITION);
        setPower(1f);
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
        setTargetPosition(0);

        if (retraction != null) {
            retraction.stop();
        }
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

    /**
     * set the motor target position
     * @param position target position
     */
    public void setTargetPosition(int position) {
        targetPosition = position;
        slides.setTargetPosition(encoderBase + targetPosition);
    }

    /**
     * get the current encoder target position
     * @return current encoder target position
     */
    public int getTargetPosition() {
        return targetPosition;
    }

    public void retract(Supplier<Float> power, Runnable action) {
        if (retraction != null) {
            retraction.setRetract(power, () -> {
                action.run();
                resetPosition();
                setPower(0f);
            });
        }
    }

    public void retract(Supplier<Float> power) {
        if (retraction != null) {
            retraction.setRetract(power, () -> {
                resetPosition();
                setPower(0f);
            });
        }
    }

    public void retract(float power) {
        if (retraction != null) {
            retraction.setRetract(() -> power, () -> {
                resetPosition();
                setPower(0f);
            });
        }
    }

    public void retract(float power, Runnable action) {
        if (retraction != null) {
            retraction.setRetract(() -> power, () -> {
                action.run();
                resetPosition();
                setPower(0f);
            });
        }
    }

    public double getVelocity() {
        return slides.getVelocity();
    }

    public double getAngularVelocity(AngleUnit unit) {
        return slides.getVelocity(unit);
    }

    public boolean isRetracting() {
        return retraction.isRetract();
    }

    public boolean isBusy() {
        return slides.isBusy();
    }

    @Override
    public void update() {
        currentPos = -1;

        if (retraction != null) {
            retraction.update();
        }
    }

    public double getEncoderBase() {
        return encoderBase;
    }

    public boolean closeEnough(int target, int tolerance) {
        return Math.abs(getCurrentPosition() - target) < tolerance;
    }

    public boolean closeEnough(int tolerance) {
        return Math.abs(getCurrentPosition() - getTargetPosition()) < tolerance;
    }
}
