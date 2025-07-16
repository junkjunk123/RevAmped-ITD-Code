package revAmped.components.Hardware;

import static revAmped.components.Misc.Globals.testing;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.HashMap;
import java.util.function.DoubleSupplier;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.Scheduler;

public abstract class HwSlide2 extends HwMotor {
    protected final SlideRetractionDetector retractionDetector;
    private int currentPos = -1;
    private int encoderBase = 0;
    private int targetPosition = 0;
    public record InitActions(Runnable action, double waitMillis) {
        public InitActions() {
            this(() -> {}, 0);
        }
    }
    protected HashMap<SlideState, DoubleSupplier> powerMap = new HashMap<>();
    protected HashMap<SlideState, InitActions> initMap = new HashMap<>();
    private final Scheduler scheduler;

    protected interface SlideState {
        int position();
        default boolean isRetraction() {return false;}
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
        InitActions initActions = initMap.get(slideState);
        initActions.action().run();
        scheduler.add(new Delay(initActions.waitMillis(), () -> setTargetPosition(position)));
    }

    protected void setCurrentState(SlideState slideState, boolean runToPos) {
        this.slideState = slideState;
        InitActions initActions = initMap.get(slideState);
        initActions.action().run();
        if (runToPos) scheduler.add(new Delay(initActions.waitMillis(), () -> setTargetPosition(slideState.position())));
    }

    protected void retract(SlideState slideState) {
        targetPosition = slideState.position();
        if (!slideState.isRetraction()) throw new RuntimeException("retraction slide state isn't specified as retraction");
        setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        setCurrentState(slideState, false);
    }

    protected HwSlide2(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, SlideRetractionDetector retractionDetector, SlideState restState, Scheduler scheduler) {
        super(hardwareMap, id, direction);
        this.scheduler = scheduler;
        this.restState = restState;
        slideState = restState;
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        targetPosition = restState.position();
        this.retractionDetector = retractionDetector;
        resetPosition();
    }

    protected HwSlide2(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, SlideRetractionDetector retractionDetector, SlideState restState, SlideState initialState, Scheduler scheduler) {
        super(hardwareMap, id, direction);
        this.scheduler = scheduler;
        this.restState = restState;
        slideState = initialState;
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        targetPosition = initialState.position();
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
        updateController(targetPosition);
    }

    /**
     * get the current encoder target position
     * @return current encoder target position
     */
    public int getTargetPosition() {
        return targetPosition;
    }

    public abstract void buildStateMap();
    public abstract void buildInitMap();

    public void finetune(int val) {
        setCurrentState(slideState, targetPosition + val);
    }

    public SlideRetractionDetector limitSwitch() {
        return retractionDetector;
    }

    public abstract void updateController(int targetPosition);

    public void init() {
        buildStateMap();
        buildInitMap();
    }
}
