package revAmped.components.CommandScheduler.Old;

import java.util.ConcurrentModificationException;

import revAmped.components.Hardware.HwAnalogEncoder;

public class VoltageDelay extends DelayOld {
    private final HwAnalogEncoder voltageSensor;
    private final double thresholdValue;
    private final boolean greater;
    private final boolean continueRunning;

    public VoltageDelay(HwAnalogEncoder voltageSensor, double thresholdValue, boolean greater, Runnable action, boolean continueRunning) {
        super(action, DelayMethod.voltageSensor);
        this.voltageSensor = voltageSensor;
        this.thresholdValue = thresholdValue;
        this.greater = greater;
        this.continueRunning = continueRunning;
    }

    public VoltageDelay(HwAnalogEncoder voltageSensor, double thresholdValue, boolean greater, Runnable action) {
        this(voltageSensor, thresholdValue, greater, action, false);
    }

    public void update() throws ConcurrentModificationException {
        if (voltageSensor.getVoltage() > thresholdValue == greater && !completed) {
            action.run();
            completed = true;
        }
    }
}
