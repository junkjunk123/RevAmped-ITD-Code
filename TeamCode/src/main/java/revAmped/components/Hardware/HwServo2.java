
package revAmped.components.Hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import java.util.ArrayList;

public abstract class HwServo2 implements HwDevice {
    protected interface ServoState {
        float getPosition();
    }

    public final ServoImplEx servo;
    protected ServoState currentState;
    private final String id;
    protected float position;
    private final ServoState initialState;
    private float initialPosition;

    protected HwServo2(HardwareMap hardwareMap, String id, boolean setPosition, ServoState initialState) throws IllegalArgumentException {
        this.id = id;
        currentState = initialState;
        this.initialState = initialState;
        this.servo = hardwareMap.get(ServoImplEx.class, id);
        initialPosition = initialState.getPosition();

        if (setPosition) {
            setCurrentState(currentState);
        }
    }

    protected HwServo2(HardwareMap hardwareMap, String id, float initialPosition, ServoState initialState) throws IllegalArgumentException {
        this.id = id;
        currentState = initialState;
        this.initialState = initialState;
        this.servo = hardwareMap.get(ServoImplEx.class, id);
        this.initialPosition = initialPosition;
        setCurrentState(initialState, initialPosition);
    }

    protected float stateToPos(ServoState state) {
        return state.getPosition();
    }

    public float getPosition() {
        return position;
    }

    /**
     * IMPORTANT: USE ONLY FOR TESTERS
     * @param position to go to
     */
    public void setPosition(float position) {
        if (Math.abs(this.position - position) >= 1/255f) {
            servo.setPosition(position);
            this.position = position;
        }
    }

    protected ServoState getCurrentState() {
        return currentState;
    }

    protected void setCurrentState(ServoState state) {
        currentState = state;
        float set = state.getPosition();
        if (set != -1f) setPosition(state.getPosition());
    }

    protected void setCurrentState(ServoState state, float position) {
        currentState = state;
        setPosition(position);
    }

    protected ServoState getInitialState() {
        return initialState;
    }

    /**
     * @param range the number of degrees the servo can spin - 355 for a dongled axon, 180 for gobilda
     * @param speed seconds per 180 degrees
     * @param currentPos
     * @param targetPos
     * @return time to targetpos
     */
    public static float millisToPosition(float range, float speed, float currentPos, float targetPos) {
        return range*Math.abs(targetPos - currentPos) / 180f * speed;
    }

    @Override
    public String getId() {
        return id;
    }

    @Override
    public void update() {

    }

    public float getInitialPosition() {
        return initialPosition;
    }
}
