package revAmped.components;

import com.qualcomm.robotcore.hardware.AnalogInput;

public class VoltageDelay extends Delay{
    private final AnalogInput voltageSensor;
    private final double thresholdValue;
    private final boolean greater;

    public VoltageDelay(AnalogInput voltageSensor, double thresholdValue, boolean greater, Runnable action) {
        super(action, DelayMethod.voltageSensor);
        this.voltageSensor = voltageSensor;
        this.thresholdValue = thresholdValue;
        this.greater = greater;
    }

    public void update() {
        if (voltageSensor.getVoltage() > thresholdValue == greater && !completed) {
            action.run();
            completed = true;
        }
    }
}
