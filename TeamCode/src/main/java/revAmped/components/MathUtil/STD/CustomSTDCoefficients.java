package revAmped.components.MathUtil.STD;

import revAmped.components.MathUtil.SlideController;

public class CustomSTDCoefficients implements SlideController.SlideConstants {
    public double K, P, A, F, D, C;

    /**
     * Constructor for CustomSTDCoefficients
     * @param K Multiplier to sqrt -- heavily affects motion, often 10x SquID constant
     * @param P Tanh multiplier -- aggressiveness of tanh
     * @param A Aggressiveness of overshoot for tanh
     * @param F Feedforward added on
     * @param D Derivative value from PID
     * @param C Handles general aggressiveness of overshoot
     */
    public CustomSTDCoefficients(double K, double P, double A, double F, double D, double C) {
        this.K = K;
        this.P = P;
        this.A = A;
        this.F = F;
        this.D = D;
        this.C = C;
    }

    public void updateConstants(double K, double P, double A, double F, double D, double C) {
        this.K = K;
        this.P = P;
        this.A = A;
        this.F = F;
        this.D = D;
        this.C = C;
    }
}
