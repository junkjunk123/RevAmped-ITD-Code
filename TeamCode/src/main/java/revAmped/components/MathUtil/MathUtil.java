package revAmped.components.MathUtil;

public class MathUtil {
    public static double normalizeAnglePositive(double angleRadians) {
        double angle = angleRadians % (2*Math.PI);
        if (angle < 0) {
            return angle + 2*Math.PI;
        }

        return angle;
    }

    public static double normalizeAngleHalfPi(double angleRadians) {
        return Math.atan2(Math.sin(angleRadians), Math.cos(angleRadians));
    }
}
