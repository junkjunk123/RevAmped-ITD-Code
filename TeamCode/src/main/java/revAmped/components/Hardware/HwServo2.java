package revAmped.components.Hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import java.util.ArrayList;

public abstract class HwServo2 implements HwDevice {
    protected interface ServoState {
        String getName();
        float getPosition();
    }

    public final ServoImplEx servo;
    protected ServoState currentState;
    private final String id;
    protected float position;

    protected HwServo2(HardwareMap hardwareMap, String id, boolean setPosition) throws IllegalArgumentException {
        this.id = id;
        currentState = getInitialState();
        this.servo = hardwareMap.get(ServoImplEx.class, id);

        if (setPosition) {
            setCurrentState(currentState);
        }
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
    protected void setPosition(float position) {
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

    protected abstract ServoState getInitialState();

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
}