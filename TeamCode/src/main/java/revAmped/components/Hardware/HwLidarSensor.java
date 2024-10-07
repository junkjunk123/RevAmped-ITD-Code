package revAmped.components.Hardware;

import com.qualcomm.hardware.rev.Rev2mDistanceSensor;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DistanceSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import revAmped.components.LinearEquation;
import revAmped.components.MovingAverage;

public class HwLidarSensor extends HwDevice {
    private final DistanceSensor distanceSensor;
    private volatile double distance;
    private volatile double averageDistance;
    private volatile boolean running;
    private MovingAverage movingAverage;
    private boolean takeMovingAverage;
    public LinearEquation sensorCoefficients;

    public HwLidarSensor(String id, DistanceSensor distanceSensor, boolean startRunning, int period) {
        super(id);
        this.distanceSensor = distanceSensor;
        running = startRunning;
        movingAverage = new MovingAverage(period);
        sensorCoefficients = new LinearEquation(0,0);
    }

    public HwLidarSensor(String id, DistanceSensor distanceSensor, boolean startRunning) {
        super(id);
        this.distanceSensor = distanceSensor;
        running = startRunning;
        movingAverage = new MovingAverage(1);
        sensorCoefficients = new LinearEquation(0,0);
    }

    public HwLidarSensor(String id, DistanceSensor distanceSensor, boolean startRunning, double slope, double y_intercept) {
        super(id);
        this.distanceSensor = distanceSensor;
        running = startRunning;
        movingAverage = new MovingAverage(1);
        sensorCoefficients = new LinearEquation(slope,y_intercept);
    }

    public HwLidarSensor(String id, DistanceSensor distanceSensor, boolean startRunning, int period, double slope, double y_intercept) {
        super(id);
        this.distanceSensor = distanceSensor;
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
}