package revAmped.components.MathUtil;

public class Vector2D extends Vector {
    public Vector2D(double x, double y) {
        super(x, y);
    }

    public Vector2D rotate(double angle) {
        double radians = Math.toRadians(angle);
        double cos = Math.cos(radians);
        double sin = Math.sin(radians);
        double x = get(0) * cos - get(1) * sin;
        double y = get(0) * sin + get(1) * cos;
        return new Vector2D(x, y);
    }

    public double angle(Vector2D other) {
        double dot = dotProduct(other);
        double magnitude = magnitude() * other.magnitude();
        return Math.toDegrees(Math.acos(dot / magnitude));
    }

    public double[] toPolar() {
        double r = magnitude();
        double theta = Math.toDegrees(Math.atan2(get(1), get(0)));
        return new double[]{r, theta};
    }

    public static Vector2D fromPolar(double r, double theta) {
        double thetaRadians = Math.toRadians(theta); // Convert angle to radians

        double x = r * Math.cos(thetaRadians);
        double y = r * Math.sin(thetaRadians);

        return new Vector2D(x, y);
    }

    public double getTheta() {
        return Math.atan2(get(1), get(0));
    }
}
