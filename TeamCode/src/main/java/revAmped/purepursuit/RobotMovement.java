package revAmped.purepursuit;


import static revAmped.purepursuit.RobotUtilities.MovementVars.movement_turn;
import static revAmped.purepursuit.RobotUtilities.MovementVars.movement_x;
import static revAmped.purepursuit.RobotUtilities.MovementVars.movement_y;

import com.qualcomm.robotcore.util.RobotLog;

import org.opencv.core.Point;

import java.util.ArrayList;

import revAmped.components.Drive.Drive;
import revAmped.purepursuit.util.Range;


public class RobotMovement {

    public boolean isLast = false;

    private PidMoveFunction pidMoveFunction = new PidMoveFunction();
    private MathFunctions mathFunctions = new MathFunctions();


        //Problem: only able to use first all points follow distance
    //TODO: create a function that checks which point is on the robot so that you can choose the follow distance depending on the point
    public boolean followCurve(ArrayList<CurvePoint> allPoints, double followAngle, float finalHeading, double worldXPosition, double worldYPosition, double worldAngle_rad, Drive drive, CurvePoint lastPoint) {
        //calculating point to move towards
        CurvePoint followMe = getFollowPoint(allPoints, new Point(worldXPosition, worldYPosition), allPoints.get(0).followDistance, worldXPosition, worldYPosition, worldAngle_rad);
        //use move to point function
        if (isLast) {
            RobotLog.vv("last point", "x=%f, x=%f",(float) lastPoint.x, (float) lastPoint.y);
            return pidMoveFunction.pidMoveToPoint((float) lastPoint.x, (float) lastPoint.y, finalHeading, 0.5f, worldXPosition, worldYPosition, worldAngle_rad, drive);
        } else {
            goToPosition(followMe.x, followMe.y, followMe.moveSpeed, followAngle, followMe.turnSpeed, worldXPosition, worldYPosition, worldAngle_rad, drive);
            return false;
        }
    }


    //Given path and location return point traveling towards
    public CurvePoint getFollowPoint(ArrayList<CurvePoint> pathPoints, Point robotLocation, double followRadius,
                                     double worldXPosition, double worldYPosition, double worldAngle_rad) {
        /*
        Expanation of why you switch lines
        Once you reach one intersection on previous line you will also have another intersection on the next line
        The algorithm will always choose the next line because you will be facing forward so the angle to the next intersection
        will always be smaller
         */
        //final point to return

        int size = pathPoints.size();
        CurvePoint followme = new CurvePoint(pathPoints.get(0));
        if (Math.sqrt(Math.pow(pathPoints.get(size - 2).x - worldXPosition, 2) + Math.pow(pathPoints.get(size - 2).y - worldYPosition, 2)) < 30) {
            followme.setPoint(pathPoints.get(size - 2).toPoint());
            isLast = true;
        } else {
            //iterate through points to travel towards
            for (int i = 0; i < pathPoints.size() - 1; i++) {

                // creating new start and end lines
                CurvePoint startLine = pathPoints.get(i);
                CurvePoint endLine = pathPoints.get(i + 1);

                //calling intersection method writen in MathFunctions to find the robot and line intersection
                ArrayList<Point> intersections = mathFunctions.lineCircleIntersection(robotLocation, followRadius, startLine.toPoint(), endLine.toPoint());

            /*
            Now have to evaluate which point to follow given the multiple possible intersections between the robot and the line
             */
                //variable for holding smallest delta angle
                double closestAngle = Double.MAX_VALUE;

                //choosing point that is closest to robot heading
                //iterating through intersections
                for (Point thisIntersection : intersections) {
                    //finding angle between robot and intersection regarless of heading
                    double angle = Math.atan2(thisIntersection.y - worldYPosition, thisIntersection.x - worldXPosition);
                    //find difference bewteen angle and heading
                    double deltaAngle = Math.abs(mathFunctions.AngleWrap(angle - worldAngle_rad));
                    //if difference is less than previous smallest
                    if (deltaAngle < closestAngle) {
                        //set smallest to new smallest
                        closestAngle = deltaAngle;
                        //set point to follow
                        followme.setPoint(thisIntersection);
                    }
                }
            }
        }
        return followme;
    }

    public void goToPosition(double x, double y, double movementSpeed, double worldXPosition, double worldYPosition, double worldAngle_rad, Drive drive) {
        /*
        World Angle rad is 0 degrees forward
        Robot positioning is 0 degrees right
         */
        //hypotenuse of x and y to get distance to target
        double distanceToTarget = Math.hypot(x - worldXPosition, y - worldYPosition);
        //creates angle based on x and y not heading
        double absoluteAngleToTarget = Math.atan2(y - worldYPosition, x - worldXPosition);
        //how far you are from target in terms of heading
        double relativeAngleToPoint = mathFunctions.AngleWrap(absoluteAngleToTarget - (worldAngle_rad));
        //helps detirmine power x and ys
        double relativeXToPoint = Math.cos(relativeAngleToPoint) * distanceToTarget;
        double relativeYToPoint = Math.sin(relativeAngleToPoint) * distanceToTarget;
        //creates a power that is 0-1
        double movementXPower = relativeXToPoint / (Math.abs(relativeXToPoint) + Math.abs(relativeYToPoint));
        double movementYPower = relativeYToPoint / (Math.abs(relativeXToPoint) + Math.abs(relativeYToPoint));

        movement_x = movementXPower * movementSpeed;
        movement_y = movementYPower * movementSpeed;
        //preferred angle is 0 Angle wrap is so that robot takes shortest angle


        drive.driveLeftFront.setPower((float) (movement_y + movement_x));
        drive.driveRightFront.setPower((float) -(movement_y - movement_x));
        drive.driveLeftBack.setPower((float) (movement_y - movement_x));
        drive.driveRightBack.setPower((float) -(movement_y + movement_x));
//        RobotLog.vv("Values", "movement_x=%f, movement_y=%f, movement_turn=%f, distancetotarget=%f", movement_x, movement_y, movement_turn, distanceToTarget);
//        RobotLog.vv("Values", "AbsoluteAngle=%f, RelativeAngle=%f, WorldAngleRad=%f", absoluteAngleToTarget, relativeAngleToPoint, worldAngle_rad);


    }


    /**
     * @param x
     * @param y
     * @param movementSpeed
     */
    public void goToPosition(double x, double y, double movementSpeed, double preferredAngle, double turnSpeed,
                                    double worldXPosition, double worldYPosition, double worldAngle_rad, Drive drive) {
        /*
        World Angle rad is 0 degrees forward
        Robot positioning is 0 degrees right
         */
        //hypotenuse of x and y to get distance to target
        double distanceToTarget = Math.hypot(x - worldXPosition, y - worldYPosition);
        //creates angle based on x and y not heading
        double absoluteAngleToTarget = Math.atan2(y - worldYPosition, x - worldXPosition);
        //how far you are from target in terms of heading
        double relativeAngleToPoint = mathFunctions.AngleWrap(absoluteAngleToTarget - (worldAngle_rad));
        //helps detirmine power x and ys
        double relativeXToPoint = Math.cos(relativeAngleToPoint) * distanceToTarget;
        double relativeYToPoint = Math.sin(relativeAngleToPoint) * distanceToTarget;
        //creates a power that is 0-1
        double movementXPower = relativeXToPoint / (Math.abs(relativeXToPoint) + Math.abs(relativeYToPoint));
        double movementYPower = relativeYToPoint / (Math.abs(relativeXToPoint) + Math.abs(relativeYToPoint));

        movement_x = movementXPower * movementSpeed;
        movement_y = movementYPower * movementSpeed;
        //preferred angle is 0 Angle wrap is so that robot takes shortest angle
        double relativeTurnAngle = mathFunctions.AngleWrap(relativeAngleToPoint + Math.toRadians(270) + preferredAngle);

        movement_turn = Range.clip(relativeTurnAngle / Math.toRadians(30), -1, 1) * turnSpeed;


        drive.driveLeftFront.setPower((float) (movement_y + movement_x - movement_turn));
        drive.driveRightFront.setPower((float) -(movement_y - movement_x + movement_turn));
        drive.driveLeftBack.setPower((float) (movement_y - movement_x - movement_turn));
        drive.driveRightBack.setPower((float) -(movement_y + movement_x + movement_turn));
//        RobotLog.vv("Values", "movement_x=%f, movement_y=%f, movement_turn=%f, distancetotarget=%f", movement_x, movement_y, movement_turn, distanceToTarget);
//        RobotLog.vv("Values", "AbsoluteAngle=%f, RelativeAngle=%f, WorldAngleRad=%f, RealativeTurn=%f", absoluteAngleToTarget, relativeAngleToPoint, worldAngle_rad, relativeTurnAngle);

    }

    public boolean pidMoveToPoint(float goalX, float goalY, float goalHeading, float power, float worldXPosition, float worldYPosition, float worldAngle_rad, Drive drive){
        return pidMoveFunction.pidMoveToPoint(goalX, goalY, goalHeading, power, worldXPosition, worldYPosition, worldAngle_rad, drive);
    }

    public  void resetValues() {
        pidMoveFunction.resetValues();
    }
}