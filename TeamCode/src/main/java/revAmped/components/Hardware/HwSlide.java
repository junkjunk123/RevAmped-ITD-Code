package revAmped.components.Hardware;

import com.pedropathing.util.CustomPIDFCoefficients;
import com.pedropathing.util.PIDFController;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.Supplier;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class HwSlide extends HwMotor {
    protected final HwSwitch limitSwitch;
    private int currentPos = -1;
    protected final HwSlideRetract retraction;
    private int encoderBase = 0;
    private int targetPosition = 0;
    protected PIDFController manualPIDF;
    private boolean PIDFactive = false;

    public HwSlide(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, HwSwitch limitSwitch) {
        super(hardwareMap, id, direction);
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        setTargetPosition(0);
        this.limitSwitch = limitSwitch;
        retraction = new HwSlideRetract(motor, limitSwitch);
    }

    public HwSlide(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, HwSwitch limitSwitch, CustomPIDFCoefficients pidf) {
        super(hardwareMap, id, direction);
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        setTargetPosition(0);
        this.limitSwitch = limitSwitch;
        retraction = new HwSlideRetract(motor, limitSwitch);
        manualPIDF = new PIDFController(pidf);
        setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public HwSlide(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction) {
        super(hardwareMap, id, direction);
        setTargetPosition(0);
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        limitSwitch = null;
        retraction = null;
    }

    public void stop() {
        super.stop();

        if (retraction != null) {
            retraction.stop();
        }

        PIDFactive = false;
    }

    public void runToPosition(int position) {
        if (retraction != null) {
            retraction.stop();
        }

        PIDFactive = false;

        setTargetPosition(position);
        setMode(DcMotor.RunMode.RUN_TO_POSITION);
        setPower(1f);
    }

    /**
     * @return motor encoder value
     */
    public int getCurrentPosition() {
        if (currentPos == -1) {
            currentPos = motor.getCurrentPosition() - encoderBase;
        }

        return currentPos;
    }

    /**
     * reset the motor encoder value
     */
    public void resetPosition() {
        encoderBase = motor.getCurrentPosition();
        setTargetPosition(0);

        if (retraction != null) {
            retraction.stop();
        }

        PIDFactive = false;
    }

    /**
     * set the motor target position
     * @param position target position
     */
    public void setTargetPosition(int position) {
        targetPosition = position;
        motor.setTargetPosition(encoderBase + targetPosition);
    }

    /**
     * get the current encoder target position
     * @return current encoder target position
     */
    public int getTargetPosition() {
        return targetPosition;
    }

    public void retract(Supplier<Float> power, Runnable action) {
        PIDFactive = false;
        if (retraction != null) {
            retraction.setRetract(power, () -> {
                action.run();
                resetPosition();
                setPower(0f);
            });
        }
    }

    public void retract(Supplier<Float> power) {
        PIDFactive = false;
        if (retraction != null) {
            retraction.setRetract(power, () -> {
                resetPosition();
                setPower(0f);
            });
        }
    }

    public void retract(float power) {
        PIDFactive = false;
        if (retraction != null) {
            retraction.setRetract(() -> power, () -> {
                resetPosition();
                setPower(0f);
            });
        }
    }

    public void retract(float power, Runnable action) {
        PIDFactive = false;
        if (retraction != null) {
            retraction.setRetract(() -> power, () -> {
                action.run();
                resetPosition();
                setPower(0f);
            });
        }
    }

    public boolean isRetracting() {
        return retraction.isRetract();
    }

    @Override
    public void update() {
        currentPos = -1;

        if (retraction != null) {
            retraction.update();
        }

        if (PIDFactive && manualPIDF != null) {
            manualPIDF.updatePosition(getCurrentPosition());
            setPower(manualPIDF.runPIDF());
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

    public void runToPosition(int pos, boolean useCustomPIDF) {
        if (!useCustomPIDF || manualPIDF == null) {
            runToPosition(pos);
        } else {
            PIDFactive = true;
            manualPIDF.reset();
            targetPosition = pos;
            manualPIDF.updatePosition(getCurrentPosition());
            setTargetPosition(pos);
            setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            setPower(manualPIDF.runPIDF());
        }
    }
}
