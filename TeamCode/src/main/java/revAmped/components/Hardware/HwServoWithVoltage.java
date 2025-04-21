
package revAmped.components.Hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.HashMap;

public abstract class HwServoWithVoltage extends HwServo2 {
    private final HwAnalogEncoder voltageSensor;
    protected HashMap<ServoVoltageState, Boolean> reachedMap = new HashMap<>();

    protected interface ServoVoltageState {
        default boolean usesVoltage() {
            return true;
        }
        boolean reached(double voltage);
        ServoState[] getState();
        default ServoVoltageState[] getStrongerConditions() {
            return new ServoVoltageState[] {};
        }
    }

    protected HwServoWithVoltage(HardwareMap hardwareMap, String id, boolean setPosition, ServoState initialState, HwAnalogEncoder voltage) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, initialState);
        this.voltageSensor = voltage;
    }

    protected HwServoWithVoltage(HardwareMap hardwareMap, String id, float setPosition, ServoState initialState, HwAnalogEncoder voltage) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, initialState);
        this.voltageSensor = voltage;
    }

    public double getVoltage() {
        return voltageSensor.getVoltage();
    }

    protected boolean reached(ServoVoltageState servoVoltageState) {
        boolean correctState = false;

        for (ServoState state : servoVoltageState.getState()) {
            if (state == currentState) {
                correctState = true;
                break;
            }
        }

        for (ServoVoltageState state : servoVoltageState.getStrongerConditions()) {
            if (reachedMap.get(state)) {
                reachedMap.replace(servoVoltageState, true);
                return true;
            }
        }

        if (!correctState) {
            reachedMap.replace(servoVoltageState, false);
            return false;
        }

        if (reachedMap.get(servoVoltageState)) {
            return true;
        }

        if (servoVoltageState.reached(getVoltage())) {
            reachedMap.replace(servoVoltageState, true);
            return true;
        }

        return false;
    }

    @Override
    public void setPosition(float position) {
        if (Math.abs(this.position - position) >= 1/255f) {
            reachedMap.replaceAll((k,v) -> false);
            servo.setPosition(position);
            this.position = position;
        }
    }

    @Override
    public void update() {
        voltageSensor.update();
    }

    protected abstract void initHashMap();
}