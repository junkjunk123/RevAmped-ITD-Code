package revAmped.components.Delays;

import revAmped.components.Hardware.HwVoltageSensor;

public class VoltageDelay extends Delay{
    private final HwVoltageSensor voltageSensor;
    private final double thresholdValue;
    private final boolean greater;

    public VoltageDelay(HwVoltageSensor voltageSensor, double thresholdValue, boolean greater, Runnable action) {
        super(action, DelayMethod.voltageSensor);
        this.voltageSensor = voltageSensor;
        this.thresholdValue = thresholdValue;
        this.greater = greater;
    }

    public void update() {
        voltageSensor.setRunning(true);
        if (voltageSensor.getVoltage() > thresholdValue == greater && !completed) {
            action.run();
            completed = true;
        }
    }
}
