package revAmped.components.Hardware;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import revAmped.components.MathUtil.LinearEquation;

public class HwLidarSensor extends HwDevice {
    protected final DistanceSensor distanceSensor;
    protected Double distance = (double) 0;
    private LinearEquation sensorConversion;

    public HwLidarSensor(HardwareMap hardwareMap, String id) {
        super(id);
        distanceSensor = hardwareMap.get(DistanceSensor.class, id);
    }

    public HwLidarSensor(HardwareMap hardwareMap, String id, LinearEquation sensorConversion) {
        super(id);
        distanceSensor = hardwareMap.get(DistanceSensor.class, id);
        this.sensorConversion = sensorConversion;
    }

    /**
     * @return distance (inches)
     */

    public double getDistance() {
        if (distance == null) {
            distance = distanceSensor.getDistance(DistanceUnit.INCH);

            if (sensorConversion != null) {
                distance = sensorConversion.evaluateAtInput(distance);
            }
        }

        return distance;
    }

    public void setSensorConversion(LinearEquation sensorConversion) {
        this.sensorConversion = sensorConversion;
    }

    @Override
    public void update() {
        distance = null;
    }
}