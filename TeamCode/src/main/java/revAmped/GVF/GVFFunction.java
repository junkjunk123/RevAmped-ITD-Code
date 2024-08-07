package revAmped.GVF;

import static revAmped.GVF.GVFConstants.centripetalScaling;
import static revAmped.GVF.GVFConstants.pathEndHeadingConstraint;
import static revAmped.GVF.GVFConstants.pathEndTranslationalConstraint;

import com.acmerobotics.roadrunner.geometry.Pose2d;

import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Vector;
import org.firstinspires.ftc.teamcode.roadrunner.purepursuit.geometry.Point;


public class GVFFunction {

     public GVFFunction(double[] f_x, double k, StopPointList controlPoints, Pose2d endPoint) {
          this.f_x = f_x.clone();
          this.k = k;
          this.controlPoints = controlPoints;
          this.controlPoints.addStopPoint(new StopPoint(endPoint, 0, new Runnable() {
               @Override
               public void run() {
               }
          }));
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

     public void runAction() {
          controlPoints.runAction(currentPoint-1);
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
          return MathFunctions.deltaHeading(controlPoints.headingGoal(currentPoint), currentPose.getHeading());
     }

     //f(x)-y=z, denote the polynomial f(x) as [c_n, c_{n-1},...,c_0]
     //if y=c, then denote this as [0,c]
     public double findZ(Pose2d currentPos) {
          if (f_x.length != 2 || f_x[0] != 0) {
               int x_degree = f_x.length - 1;

               if (x_degree > 0) {
                    double xsum = 0;

                    for (int i = 0; i <= x_degree; i++) {
                         xsum = xsum + Math.pow(currentPos.getX(), x_degree - i) * f_x[i];
                    }

                    return xsum - currentPos.getY();
               } else {
                    return f_x[0];
               }
          } else {
               return currentPos.getY();
          }
     }

     public double[] calcNabla(Pose2d currentPos) {
          if (f_x.length != 2 || f_x[0] != 0) {
               int deriv_degree = f_x.length - 2;

               if (deriv_degree > 0) {
                    double derivsum = 0;

                    for (int i = 0; i <= deriv_degree; i++) {
                         derivsum = derivsum + Math.pow(currentPos.getX(), deriv_degree - i) * f_x[i] * (deriv_degree - i + 1);
                    }

                    double[] nabla = {derivsum, -1};
                    return nabla;
               } else {
                    return new double[] {0,-1};
               }
          } else {
               double[] nabla = {1,0};
               return nabla;
          }
     }

     public Point resultantVector(double[] nabla, double Z, Pose2d currentPos) { //k is a modifier on the orthogonal vector field
          return new Point (1-k*Z*nabla[0]+currentPos.getX(),nabla[0]+k*Z+currentPos.getY());
     }

     public Point resultantPoint(Pose2d currentPose) { //k is a modifier on the orthogonal vector field
          return resultantVector(calcNabla(currentPose), findZ(currentPose), currentPose);
     }

     public Vector resultantVector(Pose2d currentPose, double[] calcNabla, double findZ) { //k is a modifier on the orthogonal vector field
          Point resultantVector = resultantVector(calcNabla, findZ(currentPose), currentPose);
          return MathFunctions.pointToVector(new Point(currentPose.getX(),currentPose.getY()),resultantVector);
     }

     /**
      * This returns a Vector in the direction the robot must go to account for only centripetal
      * force.
      * <p>
      * Note: This vector is clamped to be between [0, 1] in magnitude.
      *
      * @return returns the centripetal force correction vector.
      */
     /*
     public Vector centripetalForceCalculator(double [] nabla, Vector velocity,
                                              Pose2d currentPos, double centripetalScaling, ObstacleList obstacleList, double[] obstacleState, double currentpsi, double[] psiprimes, Point guidanceVector) {
          double curvature, curvature1, curvature2;
          double yprime = nabla[0], ydoubleprime = 0;
          int secondderiv_degree = f_x.length-3;

          Vector guidingVector = MathFunctions.pointToVector(MathFunctions.pose2dToPoint(currentPos), guidanceVector);

          if (obstacleState[1] == 2) {
               double psidoubleprime = -obstacleList.Obstacles.get((int) obstacleState[0]).psi[1]/obstacleList.Obstacles.get((int) obstacleState[0]).psi[0];
               double psiprime = -psiprimes[0]/psiprimes[1];
               curvature = Math.abs(psidoubleprime)/Math.pow(1+Math.pow(psiprime,2),1.5);

               if (Double.isNaN(curvature)) {
                    return new Vector();
               } else {
                    Vector centripetalForce = new Vector(MathFunctions.clamp(centripetalScaling *
                                    GVFConstants.mass * Math.pow(MathFunctions.dotProduct(velocity,
                                    MathFunctions.normalizeVector(guidingVector)), 2) * curvature,
                            -1, 1), guidingVector.getTheta() + Math.PI / 2 * MathFunctions.getSign(guidingVector.getTheta()));
                    return centripetalForce;
               }
          } else if (obstacleState[1] == 1) {
               double psidoubleprime = -obstacleList.Obstacles.get((int) obstacleState[0]).psi[1]/obstacleList.Obstacles.get((int) obstacleState[0]).psi[0];
               double psiprime = -psiprimes[0]/psiprimes[1];

               for (int i=0; i <= secondderiv_degree; i++) {
                    ydoubleprime = ydoubleprime + Math.pow(currentPos.getX(),secondderiv_degree-i) * f_x[i] *
                            (secondderiv_degree-i+2) * (secondderiv_degree - i + 1);
               }

               curvature1 = Math.abs(psidoubleprime)/Math.pow(1+Math.pow(psiprime,2),1.5);
               curvature2 = Math.abs(ydoubleprime)/Math.pow(1+Math.pow(yprime,2),1.5);

               curvature = curvature1*Math.sin(currentpsi + obstacleList.Obstacles.get((int) obstacleState[0]).psi[3])/Math.sin(obstacleList.Obstacles.get((int) obstacleState[0]).psi[3])
                       + curvature2 * (1-Math.sin(currentpsi + obstacleList.Obstacles.get((int) obstacleState[0]).psi[3])/Math.sin(obstacleList.Obstacles.get((int) obstacleState[0]).psi[3]));

               if (Double.isNaN(curvature)) {
                    return new Vector();
               } else {
                    Vector centripetalForce = new Vector(MathFunctions.clamp(centripetalScaling *
                                    GVFConstants.mass * Math.pow(MathFunctions.dotProduct(velocity,
                                    MathFunctions.normalizeVector(guidingVector)), 2) * curvature,
                            -1, 1), guidingVector.getTheta() + Math.PI / 2 * MathFunctions.getSign(guidingVector.getTheta()));
                    return centripetalForce;
               }
          } else {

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
                                    MathFunctions.normalizeVector(guidingVector)), 2) * curvature,
                            -1, 1), guidingVector.getTheta() + Math.PI / 2 * MathFunctions.getSign(guidingVector.getTheta()));
                    return centripetalForce;
               }
          }
     }
      */

     public Vector centripetalForceCalculator(Vector velocity,
                                              Pose2d currentPos, ObstacleList obstacleList, double[] obstacleState, Point guidanceVector, double[] nabla, double currentPsi, double[] psiPrimes) {
         return new Vector();
     }

     public Pose2d endPoint;
     protected double [] f_x;
     double k;
     public StopPointList controlPoints;
     int currentPoint;

     public Point reactiveFieldPoint (double[] psi, Point obstacleLocation, double k_r, Pose2d currentPos, double currentPsi, double[] psiprimes) { //k_r is a multiplier on orthogonal part
          double currentpsi, currentpartialxpsi, currentpartialypsi;

          currentpsi = findPsi(currentPos, psi, obstacleLocation);

          currentpartialxpsi = psiprimes[0];
          currentpartialypsi = psiprimes[1];

          double [] tangential = {-currentpartialypsi, currentpartialxpsi};
          double [] orthogonal = {-k_r*currentpsi*currentpartialxpsi,-k_r*currentpsi*currentpartialypsi};

          return new Point(-currentpartialypsi - k_r*currentpsi*currentpartialxpsi + currentPos.getX(), currentpartialxpsi - k_r*currentpsi*currentpartialypsi+currentPos.getY());
     }

     public double findPsi(Pose2d currentPos, double[] psi, Point obstacleLocation) {
          return Math.pow(currentPos.getX()-obstacleLocation.x,2)/psi[0]+Math.pow(currentPos.getY()-obstacleLocation.y,2)/psi[1]-psi[2];
     }

     public double findPsi(Pose2d currentPos, ObstacleList obstacleList, double[] obstacleState) {
          return Math.pow(currentPos.getX()-obstacleList.Obstacles.get((int) obstacleState[0]).obstacleLocation.x,2)/obstacleList.Obstacles.get((int) obstacleState[0]).psi[0]+Math.pow(currentPos.getY()-obstacleList.Obstacles.get((int) obstacleState[0]).obstacleLocation.y,2)/obstacleList.Obstacles.get((int) obstacleState[0]).psi[1]-obstacleList.Obstacles.get((int) obstacleState[0]).psi[2];
     }

     public double[] findPsiPrimes(Pose2d currentPos, double[] psi, Point obstacleLocation) {
          return new double[] {2*(currentPos.getX()-obstacleLocation.x)/psi[0], 2*(currentPos.getY()-obstacleLocation.y)/psi[1]};
     }

     public double[] findPsiPrimes(Pose2d currentPos, ObstacleList obstacleList, double[] obstacleState) {
          return new double[] {2*(currentPos.getX()-obstacleList.Obstacles.get((int) obstacleState[0]).obstacleLocation.x)/obstacleList.Obstacles.get((int) obstacleState[0]).psi[0], 2*(currentPos.getY()-obstacleList.Obstacles.get((int) obstacleState[0]).obstacleLocation.y)/obstacleList.Obstacles.get((int) obstacleState[0]).psi[1]};
     }

     //let the reactive equation be (x-x_0)^2/a+(y-y_0)^2/b-c=0, and the repulsive equation be x^2/a+y^2/b-c=d
     //note that d is negative and c is positive such that -c < d < 0
     //a and b are positive
     //then let psi={a,b,c,d} and obstacle location be (x_0,y_0)
     public Vector reactiveFieldVector(double[] psi, Point obstacleLocation, double k_r, Pose2d currentPos) {
          Point vectorPoint = reactiveFieldPoint(psi, obstacleLocation, k_r, currentPos, findPsi(currentPos, psi, obstacleLocation), findPsiPrimes(currentPos, psi, obstacleLocation));

          return MathFunctions.pointToVector(new Point(currentPos.getX(),currentPos.getY()),vectorPoint);
     }

     public Point vectorFieldComposition(ObstacleList obstacleList, Pose2d currentPos, double[] obstacleState, double[] nabla, double foundZ, double currentPsi, double[] psiprimes) {

          int obstacle = (int) obstacleState[0];
          double importantCurrentPsi = obstacleState[2];

          double [] importantPsi = obstacleList.Obstacles.get(obstacle).getPsi();
          Point importantObstacleLocation = obstacleList.Obstacles.get(obstacle).getLocation();
          double importantk_r = obstacleList.Obstacles.get(obstacle).getK_r();

          if (obstacleState[1] == 2) {
               return reactiveFieldPoint(importantPsi, importantObstacleLocation, importantk_r, currentPos, currentPsi, psiprimes);
          } else if (obstacleState[1] == 1) {
               Vector reactiveField = reactiveFieldVector(importantPsi, importantObstacleLocation, importantk_r, currentPos);
               Vector generalField = resultantVector(currentPos, nabla, foundZ);

               double reactivePartX = (1-(Math.sin(importantCurrentPsi + importantPsi[3])/Math.sin(importantPsi[3]))) * reactiveField.getXComponent();
               double reactivePartY = (1-(Math.sin(importantCurrentPsi + importantPsi[3])/Math.sin(importantPsi[3]))) * reactiveField.getYComponent();
               double generalPartX = (Math.sin(importantCurrentPsi + importantPsi[3])/Math.sin(importantPsi[3])) * generalField.getXComponent();
               double generalPartY = (Math.sin(importantCurrentPsi + importantPsi[3])/Math.sin(importantPsi[3])) * generalField.getYComponent();

               if (reactivePartX + generalPartX == 0 && reactivePartY + generalPartY == 0) {
                    return MathFunctions.vectorToPoint(reactiveField, currentPos);
               } else {
                    return new Point (reactivePartX + generalPartX + currentPos.getX(), reactivePartY + generalPartY + currentPos.getY());
               }
          } else {
               return resultantPoint(currentPos);
          }
     }

     public double[] obstacleState(ObstacleList obstacleList, Pose2d currentPos) {
          int state = 0;

          int obstacle = 0;
          double importantCurrentPsi = 0;

          for (int i = 0; i < obstacleList.Obstacles.size(); i++) {
               double [] psi = obstacleList.Obstacles.get(i).getPsi();
               Point obstacleLocation = obstacleList.Obstacles.get(i).getLocation();

               double currentPsi = findPsi(currentPos, psi, obstacleLocation);

               if (currentPsi < psi[3]) {
                    state = 2;
                    obstacle = i;
                    importantCurrentPsi = currentPsi;
               } else if (currentPsi < 0) {
                    state = 1;
                    obstacle = i;
                    importantCurrentPsi = currentPsi;
               }
          }

          return new double[] {(double) obstacle, (double) state, importantCurrentPsi};
     }
}