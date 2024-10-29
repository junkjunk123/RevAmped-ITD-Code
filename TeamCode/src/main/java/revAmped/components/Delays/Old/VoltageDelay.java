package revAmped.components.Delays.Old;

import java.util.ConcurrentModificationException;

import revAmped.components.Hardware.HwVoltageSensor;

public class VoltageDelay extends DelayOld {
    private final HwVoltageSensor voltageSensor;
    private final double thresholdValue;
    private final boolean greater;
    private final boolean continueRunning;

    public VoltageDelay(HwVoltageSensor voltageSensor, double thresholdValue, boolean greater, Runnable action, boolean continueRunning) {
        super(action, DelayMethod.voltageSensor);
        this.voltageSensor = voltageSensor;
        this.thresholdValue = thresholdValue;
        this.greater = greater;
        this.continueRunning = continueRunning;
    }

    public VoltageDelay(HwVoltageSensor voltageSensor, double thresholdValue, boolean greater, Runnable action) {
        this(voltageSensor, thresholdValue, greater, action, false);
    }

    public void update() throws ConcurrentModificationException {
        voltageSensor.setRunning(true);
        if (voltageSensor.getVoltage() > thresholdValue == greater && !completed) {
            action.run();
            completed = true;
            voltageSensor.setRunning(continueRunning);
        }
    }
}
