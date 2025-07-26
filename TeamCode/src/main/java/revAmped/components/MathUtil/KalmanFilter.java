//
// Source code recreated from a .class file by IntelliJ IDEA
// (powered by FernFlower decompiler)
//

package revAmped.components.MathUtil;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class KalmanFilter {
    public static class KalmanFilterParameters {
        public double modelCovariance;
        public double dataCovariance;

        public KalmanFilterParameters(double modelCovariance, double dataCovariance) {
            this.modelCovariance = modelCovariance;
            this.dataCovariance = dataCovariance;
        }
    }

    private KalmanFilterParameters parameters;
    private double state;
    private double variance;
    private double kalmanGain;
    private double previousState;
    private double previousVariance;

    public KalmanFilter(KalmanFilterParameters parameters) {
        this.parameters = parameters;
        this.reset();
    }

    public KalmanFilter(KalmanFilterParameters parameters, double startState, double startVariance, double startGain) {
        this.parameters = parameters;
        this.reset(startState, startVariance, startGain);
    }

    public void reset(double startState, double startVariance, double startGain) {
        this.state = startState;
        this.previousState = startState;
        this.variance = startVariance;
        this.previousVariance = startVariance;
        this.kalmanGain = startGain;
    }

    public void reset() {
        this.reset(0.0, 1.0, 1.0);
    }

    public void update(double updateData, double updateProjection) {
        this.state = this.previousState + updateData;
        this.variance = this.previousVariance + this.parameters.modelCovariance;
        this.kalmanGain = this.variance / (this.variance + this.parameters.dataCovariance);
        this.state += this.kalmanGain * (updateProjection - this.state);
        this.variance *= 1.0 - this.kalmanGain;
        this.previousState = this.state;
        this.previousVariance = this.variance;
    }

    public double getState() {
        return this.state;
    }

    public void debug(Telemetry telemetry) {
        telemetry.addData("state", this.state);
        telemetry.addData("variance", this.variance);
        telemetry.addData("Kalman gain", this.kalmanGain);
    }
}
