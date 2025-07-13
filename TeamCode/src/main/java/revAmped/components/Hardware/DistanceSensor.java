package revAmped.components.Hardware;

import static revAmped.components.Misc.Globals.testing;

import com.qualcomm.robotcore.hardware.HardwareMap;

import revAmped.components.MathUtil.LinearFunction;

public abstract class DistanceSensor implements HwDevice {
    protected Double distance = 0.0;
    private LinearFunction sensorConversion;
    private final String id;

    protected DistanceSensor(HardwareMap hardwareMap, String id) {
        this.id = id;
        if (!testing) {
            try {
                initialize(hardwareMap);
            } catch (Exception e) {
                throw new IllegalArgumentException("Distance Sensor: " + id + " not found");
            }
        }
    }

    protected DistanceSensor(HardwareMap hardwareMap, String id, LinearFunction sensorConversion) {
        this.id = id;
        this.sensorConversion = sensorConversion;
        if (!testing) {
            try {
                initialize(hardwareMap);
            } catch (Exception e) {
                throw new IllegalArgumentException("Distance Sensor: " + id + " not found");
            }
        }
    }

    public abstract double updateSensorRead();
    protected abstract void initialize(HardwareMap hardwareMap);

    public Double getDistance() {
        if (distance == null) {
            if (!testing) distance = sensorConversion.evaluateAtInput(updateSensorRead());
            else distance = 1.0;
        }

        return distance;
    }

    @Override
    public String getId() {
        return id;
    }

    @Override
    public void update() {
        distance = null;
    }

    public void setSensorConversion(LinearFunction sensorConversion) {
        this.sensorConversion = sensorConversion;
    }
}
