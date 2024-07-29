package revAmped.GVF;


import com.acmerobotics.roadrunner.geometry.Pose2d;

import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Vector;
import org.firstinspires.ftc.teamcode.roadrunner.purepursuit.geometry.Point;

public class MathFunctions {
    public static double distance(Pose2d pose, Pose2d point) {
        return Math.sqrt(Math.pow(pose.getX()-point.getX(), 2) + Math.pow(pose.getY()-point.getY(), 2));
    }

    public static double distance(Point pose, Point point) {
        return Math.sqrt(Math.pow(pose.x-point.x, 2) + Math.pow(pose.y-point.y, 2));
    }

    public static double distance(Pose2d pose, Point point) {
        return Math.sqrt(Math.pow(pose.getX()-point.x, 2) + Math.pow(pose.getY()-point.y, 2));
    }

    public static double distance(Point point, Pose2d pose) {
        return Math.sqrt(Math.pow(pose.getX()-point.x, 2) + Math.pow(pose.getY()-point.y, 2));
    }

    public static double deltaHeading(Pose2d currentPos, Pose2d targetPos) {
        return targetPos.getHeading() - currentPos.getHeading();
    }

    public static double deltaHeadingUnsigned(Pose2d currentPos, Pose2d targetPos) {
        return Math.abs(targetPos.getHeading() - currentPos.getHeading());
    }

    public static double deltaHeadingUnsigned(Double currentPos, Double targetPos) {
        return Math.abs(targetPos - currentPos);
    }

    public static double deltaHeading(Double currentPos, Double targetPos) {
        return targetPos - currentPos;
    }


        /**
         * This is a simple implementation of the choose function in math. It's equivalent to the number
         * of ways you can choose r items from n total items, if only which items got picked and not the
         * order of picking the items mattered.
         *
         * @param n this is how many you want to choose from.
         * @param r this is how many you want to choose.
         * @return returns the result of the "n choose r" function.
         */
        public static double nCr(int n, int r) {
            double num = 1;
            double denom = 1;

            // this multiplies up the numerator of the nCr function
            for (int i = n; i > n-r; i--) {
                num *= i;
            }

            // this multiplies up the denominator of the nCr function
            for (int i = 1; i <=r; i++) {
                denom *= i;
            }

            return num/denom;
        }

        /**
         * This returns the sign (positive/negative) of a number.
         *
         * @param get the number.
         * @return returns the sign of the number.
         */
        public static double getSign(double get) {
            if (get == 0) return 0;
            if (get > 0) return 1;
            return -1;
        }

        /**
         * This clamps down a value to between the lower and upper bounds inclusive.
         *
         * @param num the number to be clamped.
         * @param lower the lower bound.
         * @param upper the upper bound.
         * @return returns the clamped number.
         */
        public static double clamp(double num, double lower, double upper) {
            if (num < lower) return lower;
            if (num > upper) return upper;
            return num;
        }

        /**
         * This normalizes an angle to be between 0 and 2 pi radians, inclusive.
         *
         * IMPORTANT NOTE: This method operates in radians.
         *
         * @param angleRadians the angle to be normalized.
         * @return returns the normalized angle.
         */
        public static double normalizeAngle(double angleRadians) {
            double angle = angleRadians;
            while (angle<0) angle += 2*Math.PI;
            while (angle>2*Math.PI) angle -= 2*Math.PI;
            return angle;
        }

        /**
         * This returns the smallest angle between two angles. This operates in radians.
         *
         * @param one one of the angles.
         * @param two the other one.
         * @return returns the smallest angle.
         */
        public static double getSmallestAngleDifference(double one, double two) {
            return Math.min(normalizeAngle(one-two), normalizeAngle(two-one));
        }

        /**
         * This gets the direction to turn between a start heading and an end heading. Positive is left
         * and negative is right. This operates in radians.
         *
         * @return returns the turn direction.
         */
        public static double getTurnDirection(double startHeading, double endHeading) {
            if (normalizeAngle(endHeading-startHeading) >= 0 && normalizeAngle(endHeading-startHeading) <= Math.PI) {
                return 1; // counter clock wise
            }
            return -1; // clock wise
        }



        /**
         * Copies a Vector, but with a different reference location in the memory. So basically a deep
         * copy.
         *
         * @param vector Vector to be deep copied.
         * @return returns the copied Vector.
         */
        public static Vector copyVector(Vector vector) {
            return new Vector(vector.getMagnitude(), vector.getTheta());
        }

        /**
         * This multiplies a Vector by a scalar and returns the result as a Vector.
         *
         * @param vector the Vector being multiplied.
         * @param scalar the scalar multiplying into the Vector.
         * @return returns the scaled Vector.
         */
        public static Vector scalarMultiplyVector(Vector vector, double scalar) {
            return new Vector(vector.getMagnitude()*scalar, vector.getTheta());
        }

        /**
         * This normalizes a Vector to be of magnitude 1, unless the Vector is the zero Vector.
         * In that case, it just returns back the zero Vector but with a different memory location.
         *
         * @param vector the Vector being normalized.
         * @return returns the normalized (or zero) Vector.
         */
        public static Vector normalizeVector(Vector vector) {
            if (vector.getMagnitude() == 0) {
                return new Vector(0.0, vector.getTheta());
            } else {
                return new Vector(vector.getMagnitude()/Math.abs(vector.getMagnitude()), vector.getTheta());
            }
        }

        /**
         * This returns a Vector that is the sum of the two input Vectors.
         *
         * @param one the first Vector.
         * @param two the second Vector.
         * @return returns the sum of the Vectors.
         */
        public static Vector addVectors(Vector one, Vector two) {
            Vector returnVector = new Vector();
            returnVector.setOrthogonalComponents(one.getXComponent()+two.getXComponent(), one.getYComponent()+two.getYComponent());
            return returnVector;
        }

        /**
         * This subtracts the second Vector from the first Vector and returns the result as a Vector.
         * Do note that order matters here.
         *
         * @param one the first Vector.
         * @param two the second Vector.
         * @return returns the second Vector subtracted from the first Vector.
         */
        public static Vector subtractVectors(Vector one, Vector two) {
            Vector returnVector = new Vector();
            returnVector.setOrthogonalComponents(one.getXComponent()-two.getXComponent(), one.getYComponent()-two.getYComponent());
            return returnVector;
        }

        /**
         * This computes the dot product of the two Vectors.
         *
         * @param one the first Vector.
         * @param two the second Vector.
         * @return returns the dot product of the two Vectors.
         */
        public static double dotProduct(Vector one, Vector two) {
            return one.getXComponent()*two.getXComponent() + one.getYComponent()*two.getYComponent();
        }

        /**
         * This computes the first Vector crossed with the second Vector, so a cross product.
         * Do note that order matters here.
         *
         * @param one the first Vector.
         * @param two the second Vector.
         * @return returns the cross product of the two Vectors.
         */
        public static double crossProduct(Vector one, Vector two) {
            return one.getXComponent()*two.getYComponent() - one.getYComponent()*two.getXComponent();
        }

        /**
         * This returns whether a specified value is within a second specified value by plus/minus a
         * specified accuracy amount.
         *
         * @param one first number specified.
         * @param two second number specified.
         * @param accuracy the level of accuracy specified.
         * @return returns if the two numbers are within the specified accuracy of each other.
         */
        public static boolean roughlyEquals(double one, double two, double accuracy) {
            return (one < two + accuracy && one > two - accuracy);
        }

        /**
         * This returns whether a specified number is within a second specified number by plus/minus 0.0001.
         *
         * @param one first number specified.
         * @param two second number specified.
         * @return returns if a specified number is within plus/minus 0.0001 of the second specified number.
         */
        public static boolean roughlyEquals(double one, double two) {
            return roughlyEquals(one, two, 0.0001);
        }

        public double AngleWrap(double angle){
            while (angle < -Math.PI){
                angle += 2 * Math.PI;
            }
            while (angle > Math.PI){
                angle -= 2 * Math.PI;
            }
            return angle;
        }

        public static Vector pointToVector (Point currentPos, Point targetPos) {
            return new Vector(distance(currentPos, targetPos), Math.atan((targetPos.y- currentPos.y)/(targetPos.x-currentPos.x)));
        }

        public static Point vectorToPoint (Vector vector, Pose2d currentPos) {
            return new Point(vector.getMagnitude()*Math.cos(vector.getTheta()),vector.getMagnitude()*Math.sin(vector.getTheta()));
        }

        public static Point pose2dToPoint(Pose2d currentPos) {
            return new Point(currentPos.getX(),currentPos.getY());
        }
    }



