package revAmped.components.Hardware;

import static revAmped.components.Misc.Globals.testing;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import revAmped.components.MathUtil.LinearFunction;

/**
 * Abstract class representing a distance sensor.
 * It provides methods to initialize the sensor, update its readings,
 * and retrieve the distance value.
 */
public abstract class DistanceSensor implements HwDevice, HwDevice.Sensor<Double> {
    protected Double distance = 0.0;
    private LinearFunction sensorConversion;
    private final String id;

    /**
     * Constructor for DistanceSensor.
     * Initializes the sensor with the given hardware map and ID.
     *
     * @param hardwareMap the hardware map to use for initialization
     * @param id the unique identifier for this distance sensor
     */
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

    /**
     * Constructor for DistanceSensor with a custom sensor conversion function.
     * Initializes the sensor with the given hardware map, ID, and conversion function.
     *
     * @param hardwareMap the hardware map to use for initialization
     * @param id the unique identifier for this distance sensor
     * @param sensorConversion the linear function to convert raw sensor readings to distance
     */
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

    /**
     * Updates the sensor reading.
     * This method should be implemented by subclasses to provide the actual sensor reading logic.
     *
     * @return the updated sensor reading
     */
    public abstract double updateSensorRead();

    /**
     * Initializes the distance sensor with the provided hardware map.
     * This method should be implemented by subclasses to set up the sensor.
     *
     * @param hardwareMap the hardware map containing the sensor configuration
     */
    protected abstract void initialize(HardwareMap hardwareMap);

    /**
     * Retrieves the distance measured by the sensor.
     * If the distance has not been calculated yet, it updates the sensor reading
     * and applies the conversion function to compute the distance.
     *
     * @return the distance measured by the sensor
     */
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

    /**
     * Sets the sensor conversion function.
     * This function is used to convert raw sensor readings to distance values.
     *
     * @param sensorConversion the linear function to convert raw sensor readings to distance
     */
    public void setSensorConversion(LinearFunction sensorConversion) {
        this.sensorConversion = sensorConversion;
    }

    @NonNull
    @Override
    public String toString() {
        return getId();
    }

    @Override
    public Double getReading() {
        return getDistance();
    }
}
