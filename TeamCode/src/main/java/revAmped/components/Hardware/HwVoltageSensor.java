package revAmped.components.Hardware;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class HwVoltageSensor extends HwDevice {
    private final AnalogInput voltageSensor;
    private volatile boolean running;
    private volatile double voltage;

    public HwVoltageSensor(HardwareMap hardwareMap, String id) {
        super(id);
        this.voltageSensor = hardwareMap.get(AnalogInput.class,id);
    }

    public void setRunning(boolean running) {
        this.running = running;
    }

    public void update() {
        voltage = Double.parseDouble(null);

        if (running) {
            voltage = voltageSensor.getVoltage();
        }
    }

    public boolean reached(double threshold, boolean over) {
        if (over) {
            return (voltage >= threshold);
        } else {
            return (voltage <= threshold);
        }
    }

    public double getVoltage() {
        return voltage;
    }

    public double getVoltage(boolean setRunning) {
        running = setRunning;
        return voltage;
    }

}
