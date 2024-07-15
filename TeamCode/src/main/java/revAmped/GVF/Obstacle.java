package revAmped.GVF;

import org.firstinspires.ftc.teamcode.roadrunner.purepursuit.geometry.Point;

public class Obstacle {

    //note obstacles can't have overlapping reactive zones

    public Obstacle (Point obstacleLocation, double [] psi, double k_r) {
        this.obstacleLocation = obstacleLocation;
        this.psi = psi;
        this.k_r = k_r;
    }

    Point obstacleLocation;
    double[] psi;
    double k_r;

    public Point getLocation () {return obstacleLocation;}
    public double [] getPsi () {return psi;}
    public double getK_r () {return k_r;}
}
