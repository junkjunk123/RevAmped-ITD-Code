package revAmped.components.Hardware;

import com.qualcomm.hardware.rev.Rev2mDistanceSensor;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import revAmped.components.LinearEquation;
import revAmped.components.MovingAverage;

public class HwLidarSensor extends HwDevice {
    private final DistanceSensor distanceSensor;
    private volatile double distance;
    private volatile double averageDistance;
    private volatile boolean running;
    private MovingAverage movingAverage;
    private volatile boolean takeMovingAverage;
    public LinearEquation sensorCoefficients;

    public HwLidarSensor(HardwareMap hardwareMap, String id, boolean startRunning, int period) {
        this(hardwareMap, id, startRunning, period, 0, 0);
    }

    public HwLidarSensor(HardwareMap hardwareMap, String id, boolean startRunning) {
        this(hardwareMap, id, startRunning, 0, 0,0);
    }

    public HwLidarSensor(HardwareMap hardwareMap, String id, boolean startRunning, double slope, double y_intercept) {
        this(hardwareMap, id, startRunning, 0, slope, y_intercept);
    }

    public HwLidarSensor(HardwareMap hardwareMap, String id, boolean startRunning, int period, double slope, double y_intercept) {
        super(id);
        this.distanceSensor = hardwareMap.get(DistanceSensor.class, id);
        running = startRunning;
        movingAverage = new MovingAverage(period);
        sensorCoefficients = new LinearEquation(slope,y_intercept);
    }

    private double getDistance() {
        return sensorDistanceToRealDistance(distanceSensor.getDistance(DistanceUnit.INCH));
    }

    /**
     * @param distance sensor's output distance
     * @return the real distance
     */
    private double sensorDistanceToRealDistance (double distance) {
        return sensorCoefficients.evaluateAtInput(distance);
    }

    public void update(){
        if (running) {
            distance = getDistance();
            if (takeMovingAverage) {
                movingAverage.addData(distance);
                averageDistance = movingAverage.getMovingAverageForNum();
            }
        }
    }

    public double getDistance(DistanceUnit distanceUnit) {
        return distanceUnit.fromInches(distance);
    }

    public void resumeMovingAverage() {
        takeMovingAverage = true;
        run();
    }

    public void pauseMovingAverage() {
        takeMovingAverage = false;
    }

    public void beginMovingAverage(int period) {
        movingAverage.setPeriod(period);
        resumeMovingAverage();
    }

    public void resetMovingAverage() {
        movingAverage.reset();
        resumeMovingAverage();
    }

    public double getAverageDistance() {
        return averageDistance;
    }

    public void setSensorCoefficients(double slope, double y_intercept) {
        sensorCoefficients.setSlope(slope);
        sensorCoefficients.setY_intercept(y_intercept);
    }

    public boolean isRunning() {
        return running;
    }
    public void run() {running = true;}
    public void pause() {running = false;}
}