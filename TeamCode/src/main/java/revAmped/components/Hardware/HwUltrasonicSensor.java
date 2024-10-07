package revAmped.components.Hardware;

import com.qualcomm.robotcore.hardware.AnalogInput;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import revAmped.components.LinearEquation;
import revAmped.components.MovingAverage;

public class HwUltrasonicSensor extends HwDevice {
    private final AnalogInput ultrasonicSensor;
    private volatile double distance;
    private volatile double averageDistance;
    private volatile boolean running;
    private MovingAverage movingAverage;
    private boolean takeMovingAverage;
    public LinearEquation sensorCoefficients;

    public HwUltrasonicSensor(String id, AnalogInput ultrasonicSensor, boolean startRunning, int period) {
        super(id);
        this.ultrasonicSensor = ultrasonicSensor;
        running = startRunning;
        movingAverage = new MovingAverage(period);
        sensorCoefficients = new LinearEquation(0,0);
    }

    public HwUltrasonicSensor(String id, AnalogInput ultrasonicSensor, boolean startRunning) {
        super(id);
        this.ultrasonicSensor = ultrasonicSensor;
        running = startRunning;
        movingAverage = new MovingAverage(1);
        sensorCoefficients = new LinearEquation(0,0);
    }

    public HwUltrasonicSensor(String id, AnalogInput ultrasonicSensor, boolean startRunning, int period, double slope, double y_intercept) {
        super(id);
        this.ultrasonicSensor = ultrasonicSensor;
        running = startRunning;
        movingAverage = new MovingAverage(period);
        sensorCoefficients = new LinearEquation(slope,y_intercept);
    }

    public HwUltrasonicSensor(String id, AnalogInput ultrasonicSensor, boolean startRunning, double slope, double y_intercept) {
        super(id);
        this.ultrasonicSensor = ultrasonicSensor;
        running = startRunning;
        movingAverage = new MovingAverage(1);
        sensorCoefficients = new LinearEquation(slope,y_intercept);
    }

    private double getDistance() {
        return voltageToDistance(ultrasonicSensor.getVoltage());
    }

    /**
     * @param voltage
     * @return distance in inches
     */
    private double voltageToDistance (double voltage) {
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

    public void run() {
        running = true;
    }

    public void pause() {
        running = false;
    }
}