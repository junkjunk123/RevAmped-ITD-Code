package revAmped.components.MathUtil;

public class LinearEquation {
    private double slope;
    private double y_intercept;

    public LinearEquation(double slope, double y_intercept) {
        this.slope = slope;
        this.y_intercept = y_intercept;
    }

    public double getSlope() {
        return slope;
    }

    public double getY_intercept() {
        return y_intercept;
    }

    public void setSlope(double slope) {
        this.slope = slope;
    }

    public void setY_intercept(double y_intercept) {
        this.y_intercept = y_intercept;
    }

    public double findRoot() {
        return -y_intercept/slope;
    }

    public double evaluateAtInput(double x) {
        return slope*x+y_intercept;
    }
}
