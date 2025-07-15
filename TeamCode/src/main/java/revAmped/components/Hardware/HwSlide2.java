package revAmped.components.Hardware;

import static revAmped.components.Misc.Globals.testing;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.HashMap;
import java.util.function.DoubleSupplier;

public abstract class HwSlide2 extends HwMotor {
    protected final SlideRetractionDetector retractionDetector;
    private int currentPos = -1;
    private int encoderBase = 0;
    private int targetPosition = 0;
    protected HashMap<SlideState, DoubleSupplier> powerMap;

    protected interface SlideState {
        int position();
        default boolean isRetraction() {return false;}
        default void init() {}
    }

    public interface SlideRetractionDetector {
        boolean fullyRetracted();
        default void update() {}
    }

    protected SlideState slideState;
    private final SlideState restState;

    protected SlideState getCurrentState() {
        return slideState;
    }

    protected void setCurrentState(SlideState slideState) {
        setCurrentState(slideState, true);
    }

    protected void setCurrentState(SlideState slideState, int position) {
        this.slideState = slideState;
        slideState.init();
        setTargetPosition(position);
    }

    protected void setCurrentState(SlideState slideState, boolean runToPos) {
        this.slideState = slideState;
        slideState.init();
        if (runToPos) setTargetPosition(slideState.position());
    }

    protected void retract(SlideState slideState) {
        targetPosition = slideState.position();
        if (!slideState.isRetraction()) throw new RuntimeException("retraction slide state isn't specified as retraction");
        setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        setCurrentState(slideState, false);
    }

    protected HwSlide2(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, SlideRetractionDetector retractionDetector, SlideState restState) {
        super(hardwareMap, id, direction);
        this.restState = restState;
        slideState = restState;
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        setTargetPosition(restState.position());
        this.retractionDetector = retractionDetector;
        resetPosition();
    }

    @Override
    public void update() {
        retractionDetector.update();
        currentPos = -1;
        setPower(powerMap.get(slideState).getAsDouble());

        if (slideState.isRetraction() && atBottom()) {
            resetPosition();
            setPower(0f);
            setCurrentState(restState);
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

    public void stop() {
        super.stop();
        setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    protected boolean atBottom() {
        if (slideState.equals(restState)) return true;
        return retractionDetector.fullyRetracted();
    }

    /**
     * Use for tests only
     * @param position pos to init to
     */
    public void runToPosition(int position) {
        if (!testing) motor.setTargetPosition(position + encoderBase);
        setMode(DcMotor.RunMode.RUN_TO_POSITION);
        setPower(1f);
    }

    /**
     * @return motor encoder value
     */
    public int getCurrentPosition() {
        if (currentPos == -1) {
            if (!testing) currentPos = motor.getCurrentPosition() - encoderBase;
            else currentPos = 15;
        }

        return currentPos;
    }

    /**
     * reset the motor encoder value
     */
    public void resetPosition() {
        if (!testing) encoderBase = motor.getCurrentPosition();
    }

    /**
     * set the motor target position
     * @param position target position
     */
    public void setTargetPosition(int position) {
        targetPosition = position;
    }

    /**
     * get the current encoder target position
     * @return current encoder target position
     */
    public int getTargetPosition() {
        return targetPosition;
    }

    public abstract void buildStateMap();

    public void finetune(int val) {
        setCurrentState(slideState, targetPosition + val);
    }

    public SlideRetractionDetector limitSwitch() {
        return retractionDetector;
    }
}
