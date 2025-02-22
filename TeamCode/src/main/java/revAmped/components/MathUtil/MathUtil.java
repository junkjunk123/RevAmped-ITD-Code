package revAmped.components.MathUtil;

public class MathUtil {
    public static double normalizeAngle(double angleRadians) {
        double angle = angleRadians % (2*Math.PI);
        if (angle < 0) {
            return angle + 2*Math.PI;
        }

        return angle;
    }
}
