package revAmped.purepursuit;

import static java.lang.Math.pow;
import static java.lang.Math.sqrt;

import com.qualcomm.robotcore.util.RobotLog;

import org.opencv.core.Point;

import java.util.ArrayList;

public class MathFunctions {
    /**
     * Makes sure an angle is within the range -180 to 180 degrees
     * @param angle
     * @return
     */
    public double AngleWrap(double angle){
        while(angle < -Math.PI){
            angle += 2 * Math.PI;
        }
        while(angle > Math.PI){
            angle -= 2 * Math.PI;
        }
        return angle;
    }
    //TODO: if robot does not intersect line then will appear in catch statement
    //Possibly call the function again but updating the linepoint1 to your current position???
    //calculating intersection
    public ArrayList<Point> lineCircleIntersection(Point circleCenter, double radius,
                                                   Point linePoint1, Point linePoint2){
        //making sure line is not perpendicular
        if(Math.abs(linePoint1.y - linePoint2.y) < 0.003){
            linePoint1.y = linePoint2.y + 0.003;
        }
        //slope of zero causes problem
        if(Math.abs(linePoint1.x - linePoint2.x) < 0.003){
            linePoint1.x = linePoint2.x + 0.003;
        }
        //line intersection uses quadratic equation
        // a = m^2 + 1
        //b = 2mb
        //c = b^2 - r^2
        //use symbolab and enter r^2 - x^2 = (mx + b)^2

        //slope of line
        double m1 = (linePoint2.y - linePoint1.y)/(linePoint2.x - linePoint1.x);

        //a value in quadratic
        double quadraticA = 1.0 + pow(m1,2);

        //making math easier by making the circle center 0, 0
        double x1 = linePoint1.x - circleCenter.x;
        double y1 = linePoint1.y - circleCenter.y;

        /*
        solve for b using point (x1, y1) and slope m1
        b = y1 - m1 * x1
        2mb = 2m(y1 - m1 * x1)
         */

        double quadraticB = (2.0 * m1 * y1) - (2.0 * pow(m1,2) * x1);
        /*
        knowing b's value
        c = b^2 - r^2
        insert b into equation and simplify
         */
        double quadraticC = ((pow(m1,2) * pow(x1,2))) - (2.0*y1*m1*x1) + pow(y1,2) - pow(radius,2);

        //arraylist to add the possible two intersections
        ArrayList<Point> allPoints = new ArrayList<>();

        //try finding intersection, but if not then catch exception
        try{
            //using quadratic formula with values
            //because there is plus minus there are two solutions
            double xRoot1 = (-quadraticB + sqrt(pow(quadraticB,2) - (4.0 * quadraticA * quadraticC)))/(2.0*quadraticA);
            //pluging in x value to point slope form of line
            double yRoot1 = m1 * (xRoot1 - x1) + y1;

            //put back the offset set in the beginning
            xRoot1 += circleCenter.x;
            yRoot1 += circleCenter.y;

            /*
            Because algorithm makes the equation a continous line
            if the x value of intersection is not within the lines x values
            don't use that intersection
             */

            //finding minx and max for bounding box
            double minX = linePoint1.x < linePoint2.x ? linePoint1.x : linePoint2.x;
            double maxX = linePoint1.x > linePoint2.x ? linePoint1.x : linePoint2.x;

            //check if in bounding box
            if(xRoot1 > minX && xRoot1 < maxX){
                //add it to valid intersection
                allPoints.add(new Point(xRoot1,yRoot1));
            }
            //using quadratic formula with values
            double xRoot2 = (-quadraticB - sqrt(pow(quadraticB,2) - (4.0 * quadraticA * quadraticC)))/(2.0*quadraticA);
            double yRoot2 = m1 * (xRoot2 - x1) + y1;

            //put back the offset set in the beginning
            xRoot2 += circleCenter.x;
            yRoot2 += circleCenter.y;

            //check if in bounding box
            if(xRoot2 > minX && xRoot2 < maxX){
                //add it to valid intersection
                allPoints.add(new Point(xRoot2,yRoot2));
            }
        }catch(Exception e){
            RobotLog.vv("0 Intersections", "RADIUS=%f", radius);
            //lineCircleIntersection(circleCenter, 2 * radius, linePoint1, linePoint2);
        }
        return allPoints;
    }
}