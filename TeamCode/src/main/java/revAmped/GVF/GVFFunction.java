package revAmped.GVF;

import static revAmped.GVF.GVFConstants.centripetalScaling;
import static revAmped.GVF.GVFConstants.pathEndHeadingConstraint;
import static revAmped.GVF.GVFConstants.pathEndTranslationalConstraint;

import com.acmerobotics.roadrunner.geometry.Pose2d;

import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Vector;
import org.firstinspires.ftc.teamcode.roadrunner.purepursuit.geometry.Point;


abstract class GVFFunction {

     GVFFunction(double [] f_x, double k, StopPointList controlPoints, Pose2d endPoint) {
          this.f_x = f_x.clone();
          this.k = k;
          this.controlPoints = controlPoints;
          this.endPoint = endPoint;
          currentPoint = 0;
     }
     Pose2d getEndPoint() {
          return endPoint;
     }


     public boolean isAtStopPoint(Pose2d currentPose) {
          if (controlPoints.atClosestStopPoint(currentPose, currentPoint)) {
               ++currentPoint;
               return true;
          }
          return false;
     }

     public boolean isAtFunctionEnd(Pose2d currentPose) {
          if (MathFunctions.distance(currentPose, endPoint) < pathEndTranslationalConstraint) return true;
          return false;
     }

     public double deltaFunctionEndHeading(Pose2d currentPose) {
          return MathFunctions.deltaHeading(currentPose, endPoint);
     }

     public boolean isAtFunctionEndHeading(Pose2d currentPose) {
          if (MathFunctions.deltaHeading(currentPose, endPoint) < pathEndHeadingConstraint) return true;
          return false;
     }

     public double getPointHeadingGoal(Pose2d currentPose) {
          return MathFunctions.deltaHeading(endPoint, currentPose);
     }

     //f(x)-y=z, denote the polynomial f(x) as [c_n, c_{n-1},...,c_0]
     public double findZ(Pose2d currentPos) {
          int x_degree = f_x.length-1;
          double xsum = 0;

          for (int i=0; i <= x_degree; i++) {
               xsum = xsum + Math.pow(currentPos.getX(),x_degree-i) * f_x[i];
          }

          return xsum-currentPos.getY();
     }

     public double[] calcNabla(Pose2d currentPos) {
          int deriv_degree = f_x.length-2;
          double derivsum = 0;

          for (int i=0; i <= deriv_degree; i++) {
               derivsum = derivsum + Math.pow(currentPos.getX(),deriv_degree-i) * f_x[i] * (deriv_degree-i+1);
          }

          double[] nabla = {derivsum, -1};
          return nabla;
     }

     public Point resultantVector(double[] nabla, double Z, Pose2d currentPos) { //k is a modifier on the orthogonal vector field
          return new Point (1-k*Z*nabla[0]+currentPos.getX(),nabla[0]+k*Z+currentPos.getY());
     }

     public Point resultantPoint(Pose2d currentPose) { //k is a modifier on the orthogonal vector field
          return resultantVector(calcNabla(currentPose), findZ(currentPose), currentPose);
     }

     public Vector resultantVector(Pose2d currentPose) { //k is a modifier on the orthogonal vector field
          Point resultantVector = resultantVector(calcNabla(currentPose), findZ(currentPose), currentPose);
          return new Vector(Math.sqrt(Math.pow(resultantVector.x - currentPose.getX(), 2)+Math.pow(resultantVector.y-currentPose.getY(),2)),Math.atan(resultantVector.y/ resultantVector.x));
     }

     /**
      * This returns a Vector in the direction the robot must go to account for only centripetal
      * force.
      * <p>
      * Note: This vector is clamped to be between [0, 1] in magnitude.
      *
      * @return returns the centripetal force correction vector.
      */
     public Vector centripetalForceCalculator(double [] nabla, Vector velocity,
                                              Pose2d currentPos, double centripetalScaling) {
          double curvature;
          double yprime = nabla[0], ydoubleprime = 0;
          int secondderiv_degree = f_x.length-3;

          Vector resultantVector = resultantVector(currentPos);

          for (int i=0; i <= secondderiv_degree; i++) {
               ydoubleprime = ydoubleprime + Math.pow(currentPos.getX(),secondderiv_degree-i) * f_x[i] *
                       (secondderiv_degree-i+2) * (secondderiv_degree - i + 1);
          }

          curvature = Math.abs(ydoubleprime)/Math.pow(1+Math.pow(yprime,2),1.5);
          if (Double.isNaN(curvature)) {
               return new Vector();
          } else {
               Vector centripetalForce = new Vector(MathFunctions.clamp(centripetalScaling *
                       GVFConstants.mass * Math.pow(MathFunctions.dotProduct(velocity,
                       MathFunctions.normalizeVector(resultantVector)), 2) * curvature,
                       -1, 1), resultantVector.getTheta() + Math.PI / 2 * MathFunctions.getSign(resultantVector.getTheta()));
               return centripetalForce;
          }
     }

     public Vector centripetalForceCalculator(Vector velocity,
                                              Pose2d currentPos) {
          return centripetalForceCalculator(calcNabla(currentPos), velocity, currentPos, centripetalScaling);
     }

     abstract Pose2d calculateGuidanceVector(Pose2d currentPose);
     abstract double calculateCurvature(Pose2d currentPose);

     public Pose2d endPoint;
     double [] f_x;
     double k;
     public StopPointList controlPoints;
     int currentPoint;
}
