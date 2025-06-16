package revAmped.components.Hardware;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import revAmped.components.MathUtil.LinearEquation;

public class HwUltrasonicSensor extends DistanceSensor implements HwDevice {
    protected AnalogInput distanceSensor;

    public HwUltrasonicSensor(HardwareMap hardwareMap, String id) {
        super(hardwareMap, id);

    }

    public HwUltrasonicSensor(HardwareMap hardwareMap, String id, LinearEquation sensorConversion) {
        super(hardwareMap, id, sensorConversion);

    }

    @Override
    public double updateSensorRead() {
        return distanceSensor.getVoltage();
    }

    @Override
    protected void initialize(HardwareMap hardwareMap) {
        distanceSensor = hardwareMap.get(AnalogInput.class, getId());
    }
}