package revAmped.components.Hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;

import com.qualcomm.robotcore.hardware.AnalogInput;

public class HwVoltageSensor extends HwDevice {
    private final AnalogInput voltageSensor;
    private volatile Double voltage;

    public HwVoltageSensor(HardwareMap hardwareMap, String id) {
        super(id);
        this.voltageSensor = hardwareMap.get(AnalogInput.class,id);
        voltage = (double) 0;
    }

    public void update() {
        voltage = null;
    }

    public double getVoltage() {
        if (voltage == null) {
            voltage = voltageSensor.getVoltage();
            return voltage;
        } else {
            return voltage;
        }
    }

    public AnalogInput getVoltageSensor() {
        return voltageSensor;
    }
}
