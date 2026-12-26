package revAmped.components.SlideController.STD;

import revAmped.components.SlideController.SlideController;

public class CustomSSDCoefficients implements SlideController.SlideConstants {
    public double K, F, D, C;

    /**
     * Constructor for CustomSTDCoefficients
     * @param K Multiplier to sqrt -- heavily affects motion, often 10x SquID constant
     * @param F Feedforward added on
     * @param D Derivative value from PID
     * @param C Handles general aggressiveness of overshoot
     */
    public CustomSSDCoefficients(double K, double F, double D, double C) {
        this.K = K;
        this.F = F;
        this.D = D;
        this.C = C;
    }

    public void updateConstants(double K, double F, double D, double C) {
        this.K = K;
        this.F = F;
        this.D = D;
        this.C = C;
    }
}
