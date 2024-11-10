package revAmped.components.Hardware;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class HwLidarSensor2 extends HwDevice {
    protected final DistanceSensor distanceSensor;
    protected volatile Double distance = (double) 0;

    public HwLidarSensor2(HardwareMap hardwareMap, String id) {
        super(id);
        distanceSensor = hardwareMap.get(DistanceSensor.class, id);
    }

    /**
     * @return distance (inches)
     */

    public double getDistance() {
        if (distance == null) {
            distance = distanceSensor.getDistance(DistanceUnit.INCH);
        }

        return distance;
    }

    @Override
    public void update() {
        distance = null;
    }
}
