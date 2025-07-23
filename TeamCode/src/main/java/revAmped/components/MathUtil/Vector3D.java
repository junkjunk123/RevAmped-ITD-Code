package revAmped.components.MathUtil;

public class Vector3D extends Vector {
    public Vector3D(double x, double y, double z) {
        super(x, y, z);
    }

    public Vector3D crossProduct(Vector3D other) {
        double x = get(1) * other.get(2) - get(2) * other.get(1);
        double y = get(2) * other.get(0) - get(0) * other.get(2);
        double z = get(0) * other.get(1) - get(1) * other.get(0);
        return new Vector3D(x, y, z);
    }

    public double volume(Vector3D v2, Vector3D v3) {
        Vector3D cross = crossProduct(v2);
        return Math.abs(cross.dotProduct(v3));
    }

    public double[] toSpherical() {
        double x = get(0);
        double y = get(1);
        double z = get(2);

        double r = magnitude(); // Radius
        double theta = Math.toDegrees(Math.acos(z / r)); // Polar angle
        double phi = Math.toDegrees(Math.atan2(y, x)); // Azimuthal angle

        return new double[]{r, theta, phi};
    }

    public static Vector3D fromSpherical(double r, double theta, double phi) {
        double thetaRadians = Math.toRadians(theta); // Convert polar angle to radians
        double phiRadians = Math.toRadians(phi);     // Convert azimuthal angle to radians

        double x = r * Math.sin(thetaRadians) * Math.cos(phiRadians);
        double y = r * Math.sin(thetaRadians) * Math.sin(phiRadians);
        double z = r * Math.cos(thetaRadians);

        return new Vector3D(x, y, z);
    }
}