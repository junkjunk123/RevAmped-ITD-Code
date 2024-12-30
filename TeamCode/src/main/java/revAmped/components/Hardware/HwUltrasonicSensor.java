package revAmped.components.Hardware;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import revAmped.components.MathUtil.LinearEquation;

public class HwUltrasonicSensor extends HwDevice {
    protected final AnalogInput distanceSensor;
    protected Double distance = (double) 0;
    private LinearEquation sensorConversion;

    public HwUltrasonicSensor(HardwareMap hardwareMap, String id) {
        super(id);
        distanceSensor = hardwareMap.get(AnalogInput.class, id);
    }

    public HwUltrasonicSensor(HardwareMap hardwareMap, String id, LinearEquation sensorConversion) {
        super(id);
        distanceSensor = hardwareMap.get(AnalogInput.class, id);
        this.sensorConversion = sensorConversion;
    }

    /**
     * @return distance (inches)
     */

    public double getDistance() {
        if (distance == null) {
            distance = distanceSensor.getVoltage();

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