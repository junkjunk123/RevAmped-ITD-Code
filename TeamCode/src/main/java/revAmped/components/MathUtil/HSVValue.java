package revAmped.components.MathUtil;

import androidx.annotation.NonNull;

public class HSVValue {
    private double H;
    private double S;
    private double V;

    public HSVValue(double H, double S, double V) {
        this.H = H;
        this.S = S;
        this.V = V;
    }

    public void setHSV(double h, double s, double v) {
        H = h;
        S = s;
        V = v;
    }

    public void setH(double h) {
        H = h;
    }

    public void setS(double s) {
        S = s;
    }

    public void setV(double v) {
        V = v;
    }

    public double getH() {
        return H;
    }

    public double getS() {
        return S;
    }

    public double getV() {
        return V;
    }

    @NonNull
    @Override
    public String toString() {
        return "H: " + H + " S: " + S + " V: " + V;
    }
}
