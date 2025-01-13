package revAmped.components.Hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;

import com.qualcomm.robotcore.hardware.AnalogInput;

public class HwVoltageSensor implements HwDevice {
    private final AnalogInput voltageSensor;
    private volatile Double voltage;
    private final String id;

    public HwVoltageSensor(HardwareMap hardwareMap, String id) {
        this.id = id;
        this.voltageSensor = hardwareMap.get(AnalogInput.class,id);
        voltage = (double) 0;
    }

    @Override
    public String getId() {
        return id;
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
