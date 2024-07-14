package org.firstinspires.ftc.teamcode.roadrunner.drive;
public class KalmanFilter {

    private double R;
    private double Q;
    private double cov = 1.0;

    private double x = 0.0;
    private boolean useFilter = false;


    /**
     * Constructor
     *
     * @param R Measurement noise
     * @param Q Process noise
     */
    public KalmanFilter(double R, double Q){
        this.R = R;
        this.Q = Q;
    }

    public void startKalmanFilter(double initialState) {
        x = initialState;
        useFilter = true;
    }

    public void stopKalmanFilter() { useFilter = false; }

    /**
     * Filters a measurement
     *
     * @param measurement The measurement value to be filtered
     * @param estimatedVal The controlled input value
     * @return The filtered value
     */
    public double filter(double previousVal, double estimatedVal,
                         double measurement){
        if (!useFilter) {
            this.x = estimatedVal;
        } else {
            double predX = (this.x) + (estimatedVal - previousVal);
            double predCov = (this.cov) + this.Q;

            // Kalman gain
            double K = predCov / (predCov + this.R);

            // Correction
            this.x = predX + K * (measurement - predX);
            this.cov = predCov - (K * predCov);
        }
        return this.x;
    }
}

