package revAmped.GVF;

import org.firstinspires.ftc.teamcode.roadrunner.purepursuit.geometry.Point;

public class Obstacle {

    //note obstacles can't have overlapping reactive zones

    //let the reactive equation be (x-x_0)^2/a+(y-y_0)^2/b-c=0, and the repulsive equation be x^2/a+y^2/b-c=d
    //note that d is negative and c is positive such that -c < d < 0
    //a and b are positive
    //then let psi={a,b,c,d} and obstacle location be (x_0,y_0)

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
