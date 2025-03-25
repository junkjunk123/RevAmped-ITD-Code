package revAmped.components.Hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.HashMap;

public abstract class HwServoWithVoltage extends HwServo2 {
    private final HwAnalogEncoder voltageSensor;
    protected HashMap<ServoVoltageState, Boolean> reachedMap = new HashMap<>();

    public interface ServoVoltageState {
        boolean usesVoltage();
        boolean reached();
        ServoState getState();
    }

    public HwServoWithVoltage(HardwareMap hardwareMap, String id, boolean setPosition, HwAnalogEncoder voltage) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition);
        this.voltageSensor = voltage;
    }

    public double getVoltage() {
        return voltageSensor.getVoltage();
    }

    public boolean reached(ServoVoltageState servoVoltageState) {
        if (currentState != servoVoltageState.getState()) {
            reachedMap.replace(servoVoltageState, false);
            return false;
        }

        if (reachedMap.get(servoVoltageState)) {
            return true;
        }

        if (servoVoltageState.reached()) {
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
