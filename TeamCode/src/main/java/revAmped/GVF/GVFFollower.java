package revAmped.GVF;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;
import static org.firstinspires.ftc.teamcode.pedroPathing.tuning.FollowerConstants.headingPIDFSwitch;
import static org.firstinspires.ftc.teamcode.pedroPathing.tuning.FollowerConstants.largeHeadingPIDFFeedForward;
import static org.firstinspires.ftc.teamcode.pedroPathing.tuning.FollowerConstants.largeTranslationalPIDFFeedForward;
import static org.firstinspires.ftc.teamcode.pedroPathing.tuning.FollowerConstants.smallHeadingPIDFFeedForward;
import static org.firstinspires.ftc.teamcode.pedroPathing.tuning.FollowerConstants.smallTranslationalPIDFFeedForward;
import static org.firstinspires.ftc.teamcode.pedroPathing.tuning.FollowerConstants.translationalPIDFSwitch;
import static revAmped.GVF.GVFConstants.holdPointTimeConstraint;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.geometry.Pose2d;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Vector;
import org.firstinspires.ftc.teamcode.pedroPathing.tuning.FollowerConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.util.PIDFController;
import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;
import org.firstinspires.ftc.teamcode.roadrunner.purepursuit.geometry.Point;

import java.util.ArrayList;


/**
 * This is the Follower class. It handles the actual following of the paths and all the on-the-fly
 * calculations that are relevant for movement.
 *
 * @author Anyi Lin - 10158 Scott's Bots
 * @author Aaron Yang - 10158 Scott's Bots
 * @author Harrison Womack - 10158 Scott's Bots
 * @version 1.0, 3/4/2024
 */
@Config
public class GVFFollower {
    private GVFDriveVectorScaler driveVectorScaler;

    private long holdPointTimeReached = 0;

    private Pose2d closestPose;

    private final int AVERAGED_VELOCITY_SAMPLE_NUMBER = FollowerConstants.AVERAGED_VELOCITY_SAMPLE_NUMBER;

    private int chainIndex;

    private long[] pathStartTimes;

    private boolean followingPathChain;
    private boolean holdingPosition;
    public static boolean isBusy;
    private boolean auto = true;
    private boolean reachedParametricPathEnd;
    private boolean holdPositionAtEnd;

    private double maxPower = 1;
    private double previousSmallTranslationalIntegral;
    private double previousLargeTranslationalIntegral;
    private double holdPointTranslationalScaling = FollowerConstants.holdPointTranslationalScaling;
    private double holdPointHeadingScaling = FollowerConstants.holdPointHeadingScaling;
    public double driveError;
    public double headingError;

    private long reachedParametricPathEndTime;

    private volatile double[] drivePowers;

    private Vector[] teleOpMovementVectors = new Vector[]{new Vector(), new Vector(), new Vector()};

    private ArrayList<Vector> velocities = new ArrayList<>();
    private ArrayList<Vector> accelerations = new ArrayList<>();

    private Vector averageVelocity;
    private Vector averagePreviousVelocity;
    private Vector averageAcceleration;
    private Vector smallTranslationalIntegralVector;
    private Vector largeTranslationalIntegralVector;
    public Vector driveVector;
    public Vector headingVector;
    public Vector translationalVector;
    public Vector centripetalVector;
    public Vector correctiveVector;
    public volatile GVFFunction currentGVF;

    public SampleMecanumDrive drive;
    private PIDFController smallTranslationalPIDF = new PIDFController(GVFConstants.smallTranslationalPIDFCoefficients);
    private PIDFController smallTranslationalIntegral = new PIDFController(GVFConstants.smallTranslationalIntegral);
    private PIDFController largeTranslationalPIDF = new PIDFController(GVFConstants.largeTranslationalPIDFCoefficients);
    private PIDFController largeTranslationalIntegral = new PIDFController(GVFConstants.largeTranslationalIntegral);
    private PIDFController smallHeadingPIDF = new PIDFController(GVFConstants.smallHeadingPIDFCoefficients);
    private PIDFController largeHeadingPIDF = new PIDFController(GVFConstants.largeHeadingPIDFCoefficients);
    private PIDFController smallDrivePIDF = new PIDFController(GVFConstants.smallDrivePIDFCoefficients);
    private PIDFController largeDrivePIDF = new PIDFController(GVFConstants.largeDrivePIDFCoefficients);


    public static boolean drawOnDashboard = true;
    public static boolean useTranslational = false;
    public static boolean useCentripetal = false;
    public static boolean useHeading = true;
    public static boolean useDrive = true;

    private volatile ObstacleList obstacleList;

    private volatile Pose2d guidanceVector;

    private volatile double[] obstacleState;
    private volatile double headingGoal;

    private volatile double[] nabla, psiPrimes;
    private volatile double currentZ, currentPsi;

    private volatile Point guidancePoint;
    /**
     * This creates a new Follower given a HardwareMap.
     *
     */
    public GVFFollower(SampleMecanumDrive drive, ObstacleList obstacleList) {
        this.drive = drive;
        this.obstacleList = obstacleList;
        initialize();
    }

    /**
     * This holds a Point.
     *
     */
    public void holdPoint(Pose2d holdPoint) {
        holdingPosition = true;
        isBusy = false;
        closestPose = holdPoint;
        holdPointTimeReached = System.currentTimeMillis();
    }

    /**
     * This initializes the follower.
     * In this, the DriveVectorScaler and PoseUpdater is instantiated, the drive motors are
     * initialized and their behavior is set, and the variables involved in approximating first and
     * second derivatives for teleop are set.
     */
    public void initialize() {
        driveVectorScaler = new GVFDriveVectorScaler(FollowerConstants.frontLeftVector);

        for (int i = 0; i < AVERAGED_VELOCITY_SAMPLE_NUMBER; i++) {
            velocities.add(new Vector());
        }
        for (int i = 0; i < AVERAGED_VELOCITY_SAMPLE_NUMBER / 2; i++) {
            accelerations.add(new Vector());
        }
        calculateAveragedVelocityAndAcceleration();

    }

    /**
     * This sets the maximum power the motors are allowed to use.
     *
     * @param set This caps the motor power from [0, 1].
     */
    public void setMaxPower(double set) {
        maxPower = MathFunctions.clamp(set, 0, 1);
    }

    /**
     * This handles the limiting of the drive powers array to the max power.
     */
    public void limitDrivePowers() {
        for (int i = 0; i < drivePowers.length; i++) {
            if (Math.abs(drivePowers[i]) > maxPower) {
                drivePowers[i] = maxPower * MathFunctions.getSign(drivePowers[i]);
            }
        }
    }


    /**
     * This returns the current pose from the PoseUpdater.
     *
     * @return returns the pose
     */
    public Pose2d getPose() {
        return drive.getPoseEstimate();
    }

    /**
     * This sets the current pose in the PoseUpdater without using offsets.
     *
     * @param pose The pose to set the current pose to.
     */
    public void setPose(Pose2d pose) {
        drive.setPoseEstimate(pose);
    }

    /**
     * This returns the current velocity of the robot as a Vector.
     *
     * @return returns the current velocity as a Vector.
     */
    public Pose2d getVelocity() {
        return drive.getPoseVelocity();
    }


    /**
     * This sets the starting pose. Do not run this after moving at all.
     *
     * @param pose the pose to set the starting pose to.
     */
    public void setStartingPose(Pose2d pose) {
        drive.setPoseEstimate(pose);
    }


    /**
     * This follows a GVF Function
     * This also makes the Follower hold the last Point on the Path.
     *
     */
    public void followGVF(GVFFunction func, boolean holdEnd) {
        breakFollowing();
        holdPositionAtEnd = holdEnd;
        isBusy = true;
        followingPathChain = false;
        currentGVF = func;
    }

    public Pose2d getGuidanceVector() {
        return guidanceVector;
    }

    /**
     * This follows a Path.
     *
     */
    public void followGVF(GVFFunction currentGVF) {
        this.currentGVF = currentGVF;
        followGVF(currentGVF, false);
    }


    /**
     * This calls an update to the PoseUpdater, which updates the robot's current position estimate.
     * This also updates all the Follower's PIDFs, which updates the motor powers.
     */
    public void update() {
        drive.update();

        if (holdingPosition) {
            closestPose = currentGVF.getEndPoint();

            drivePowers = driveVectorScaler.getDrivePowers(MathFunctions.scalarMultiplyVector(getTranslationalCorrection(), holdPointTranslationalScaling), MathFunctions.scalarMultiplyVector(getHeadingVector(), holdPointHeadingScaling), drive.getPoseEstimate().getHeading());

            limitDrivePowers();
            drive.setPowers(drivePowers[0], drivePowers[1], drivePowers[2], drivePowers[3]);
            if (System.currentTimeMillis() - holdPointTimeReached > holdPointTimeConstraint) {
                holdingPosition = false;
            }
        } else {
            if (isBusy) {
                if (!obstacleList.Obstacles.isEmpty()) {
                    obstacleState = currentGVF.obstacleState(obstacleList, drive.getPoseEstimate());

                    if (obstacleState[1] != 2) {
                        nabla = currentGVF.calcNabla(drive.getPoseEstimate());
                        currentZ = currentGVF.findZ(drive.getPoseEstimate());
                    } else {
                        nabla = new double[]{0, 0};
                        currentZ = 0;
                    }

                    if (obstacleState[1] != 0) {
                        currentPsi = currentGVF.findPsi(drive.getPoseEstimate(), obstacleList, obstacleState);
                        psiPrimes = currentGVF.findPsiPrimes(drive.getPoseEstimate(), obstacleList, obstacleState);
                    } else {
                        currentPsi = 0;
                        psiPrimes = new double[]{0, 0};
                    }

                    guidancePoint = currentGVF.vectorFieldComposition(obstacleList, drive.getPoseEstimate(), obstacleState, nabla, currentZ, currentPsi, psiPrimes);
                } else {
                    nabla = currentGVF.calcNabla(drive.getPoseEstimate());
                    currentZ = currentGVF.findZ(drive.getPoseEstimate());
                    currentPsi = 0;
                    psiPrimes = new double[]{0, 0};
                    guidancePoint = currentGVF.resultantVector(nabla, currentZ, drive.getPoseEstimate());
                }

                    headingGoal = currentGVF.getPointHeadingGoal(drive.getPoseEstimate());

                    guidanceVector = new Pose2d(guidancePoint.x, guidancePoint.y, headingGoal);
                    closestPose = guidanceVector;
                    drivePowers = driveVectorScaler.getDrivePowers(new Vector(), getHeadingVector(), drive.getPoseEstimate().getHeading());

                    limitDrivePowers();
                    drive.setPowers(drivePowers[0], drivePowers[1], drivePowers[2], drivePowers[3]);
            }
            if (currentGVF.isAtFunctionEnd(drive.getPoseEstimate())) {
                breakFollowing();
            }
            if (currentGVF.isAtStopPoint(drive.getPoseEstimate())) {
                drive.turnAsync(currentGVF.getPointHeadingGoal(drive.getPoseEstimate()));
                currentGVF.runAction();
                holdPoint(drive.getPoseEstimate());
            }
        }
    }

    public double[] getNabla() {
        return nabla;
    }

    public double getCurrentZ() {
        return currentZ;
    }
    /**
     * This calculates an averaged approximate velocity and acceleration. This is used for a
     * real-time correction of centripetal force, which is used in teleop.
     */
    public void calculateAveragedVelocityAndAcceleration() {
        averageVelocity = new Vector();
        averagePreviousVelocity = new Vector();

        for (int i = 0; i < velocities.size() / 2; i++) {
            averageVelocity = MathFunctions.addVectors(averageVelocity, velocities.get(i));
        }
        averageVelocity = MathFunctions.scalarMultiplyVector(averageVelocity, 1.0 / ((double) velocities.size() / 2));

        for (int i = velocities.size() / 2; i < velocities.size(); i++) {
            averagePreviousVelocity = MathFunctions.addVectors(averagePreviousVelocity, velocities.get(i));
        }
        averagePreviousVelocity = MathFunctions.scalarMultiplyVector(averagePreviousVelocity, 1.0 / ((double) velocities.size() / 2));

        accelerations.add(MathFunctions.subtractVectors(averageVelocity, averagePreviousVelocity));
        accelerations.remove(accelerations.size() - 1);

        averageAcceleration = new Vector();

        for (int i = 0; i < accelerations.size(); i++) {
            averageAcceleration = MathFunctions.addVectors(averageAcceleration, accelerations.get(i));
        }
        averageAcceleration = MathFunctions.scalarMultiplyVector(averageAcceleration, 1.0 / accelerations.size());
    }


    /**
     * This resets the PIDFs and stops following the current Path.
     */
    public void breakFollowing() {
        holdingPosition = false;
        isBusy = false;
        reachedParametricPathEnd = false;
        smallDrivePIDF.reset();
        largeDrivePIDF.reset();
        smallHeadingPIDF.reset();
        largeHeadingPIDF.reset();
        smallTranslationalPIDF.reset();
        smallTranslationalIntegral.reset();
        smallTranslationalIntegralVector = new Vector();
        previousSmallTranslationalIntegral = 0;
        largeTranslationalPIDF.reset();
        largeTranslationalIntegral.reset();
        largeTranslationalIntegralVector = new Vector();
        previousLargeTranslationalIntegral = 0;
        driveVector = new Vector();
        headingVector = new Vector();
        translationalVector = new Vector();
        centripetalVector = new Vector();
        correctiveVector = new Vector();
        driveError = 0;
        headingError = 0;

        drive.setPowers(0, 0, 0, 0);
    }

    /**
     * This returns if the Follower is currently following a Path or a PathChain.
     *
     * @return returns if the Follower is busy.
     */
    public boolean isBusy() {
        return isBusy;
    }



    /**
     * This returns a Vector in the direction of the robot that contains the heading correction
     * as its magnitude. Positive heading correction turns the robot counter-clockwise, and negative
     * heading correction values turn the robot clockwise. So basically, Pedro Pathing uses a right-
     * handed coordinate system.
     * <p>
     * Note: This vector is clamped to be at most 1 in magnitude.
     *
     * @return returns the heading vector.
     */
    public Vector getHeadingVector() {
        if (!useHeading) return new Vector();
        headingError = MathFunctions.getTurnDirection(drive.getPoseEstimate().getHeading(), headingGoal) * MathFunctions.getSmallestAngleDifference(drive.getPoseEstimate().getHeading(), headingGoal);
        if (Math.abs(headingError) < headingPIDFSwitch) {
            smallHeadingPIDF.updateError(headingError);
            headingVector = new Vector(MathFunctions.clamp(smallHeadingPIDF.runPIDF() + smallHeadingPIDFFeedForward * MathFunctions.getTurnDirection(drive.getPoseEstimate().getHeading(), headingGoal), -1, 1), drive.getPoseEstimate().getHeading());
            return MathFunctions.copyVector(headingVector);
        }
        largeHeadingPIDF.updateError(headingError);
        headingVector = new Vector(MathFunctions.clamp(largeHeadingPIDF.runPIDF() + largeHeadingPIDFFeedForward * MathFunctions.getTurnDirection(drive.getPoseEstimate().getHeading(), headingGoal), -1, 1), drive.getPoseEstimate().getHeading());
        return MathFunctions.copyVector(headingVector);
    }

    /**
     * This returns a combined Vector in the direction the robot must go to correct both translational
     * error as well as centripetal force.
     * <p>
     * Note: This vector is clamped to be at most 1 in magnitude.
     *
     * @return returns the corrective vector.
     */
    public Vector getCorrectiveVector() {
        Vector centripetal = getCentripetalForceCorrection();
        Vector translational = getTranslationalCorrection();
        Vector corrective = MathFunctions.addVectors(centripetal, translational);

        if (corrective.getMagnitude() > 1) {
            return MathFunctions.addVectors(centripetal, MathFunctions.scalarMultiplyVector(translational, driveVectorScaler.findNormalizingScaling(centripetal, translational)));
        }

        correctiveVector = MathFunctions.copyVector(corrective);

        return corrective;
    }

    /**
     * This returns a Vector in the direction the robot must go to account for only translational
     * error.
     * <p>
     * Note: This vector is clamped to be at most 1 in magnitude.
     *
     * @return returns the translational correction vector.
     */
    public Vector getTranslationalCorrection() {
        if (!useTranslational) return new Vector();
        Vector translationalVector = new Vector();
        double x = closestPose.getX() - drive.getPoseEstimate().getX();
        double y = closestPose.getY() - drive.getPoseEstimate().getY();
        translationalVector.setOrthogonalComponents(x, y);

        if (!(currentGVF.isAtFunctionEnd(drive.getPoseEstimate()))) {
            translationalVector = MathFunctions.subtractVectors(translationalVector,
                    new Vector(MathFunctions.dotProduct(translationalVector,
                            MathFunctions.normalizeVector(new Vector(1, guidanceVector.getHeading()))),
                            guidanceVector.getHeading()));

            smallTranslationalIntegralVector = MathFunctions.subtractVectors(smallTranslationalIntegralVector,
                    new Vector(MathFunctions.dotProduct(smallTranslationalIntegralVector,
                            MathFunctions.normalizeVector(new Vector(1, guidanceVector.getHeading()))),
                            guidanceVector.getHeading()));
            largeTranslationalIntegralVector = MathFunctions.subtractVectors(largeTranslationalIntegralVector,
                    new Vector(MathFunctions.dotProduct(largeTranslationalIntegralVector,
                            MathFunctions.normalizeVector(new Vector(1, guidanceVector.getHeading()))),
                            guidanceVector.getHeading()));
        }

        if (MathFunctions.distance(drive.getPoseEstimate(), closestPose) < translationalPIDFSwitch) {
            smallTranslationalIntegral.updateError(translationalVector.getMagnitude());
            smallTranslationalIntegralVector = MathFunctions.addVectors(smallTranslationalIntegralVector,
                    new Vector(smallTranslationalIntegral.runPIDF() - previousSmallTranslationalIntegral, translationalVector.getTheta()));
            previousSmallTranslationalIntegral = smallTranslationalIntegral.runPIDF();

            smallTranslationalPIDF.updateError(translationalVector.getMagnitude());
            translationalVector.setMagnitude(smallTranslationalPIDF.runPIDF() + smallTranslationalPIDFFeedForward);
            translationalVector = MathFunctions.addVectors(translationalVector, smallTranslationalIntegralVector);
        } else {
            largeTranslationalIntegral.updateError(translationalVector.getMagnitude());
            largeTranslationalIntegralVector = MathFunctions.addVectors(largeTranslationalIntegralVector, new Vector(largeTranslationalIntegral.runPIDF() - previousLargeTranslationalIntegral, translationalVector.getTheta()));
            previousLargeTranslationalIntegral = largeTranslationalIntegral.runPIDF();

            largeTranslationalPIDF.updateError(translationalVector.getMagnitude());
            translationalVector.setMagnitude(largeTranslationalPIDF.runPIDF() + largeTranslationalPIDFFeedForward);
            translationalVector = MathFunctions.addVectors(translationalVector, largeTranslationalIntegralVector);
        }

        translationalVector.setMagnitude(MathFunctions.clamp(translationalVector.getMagnitude(), 0, 1));

        this.translationalVector = MathFunctions.copyVector(translationalVector);

        return translationalVector;
    }

    /**
     * This returns the raw translational error, or how far off the closest point the robot is.
     *
     * @return This returns the raw translational error as a Vector.
     */
    public Vector getTranslationalError() {
        Vector error = new Vector();
        double x = closestPose.getX() - drive.getPoseEstimate().getX();
        double y = closestPose.getY() - drive.getPoseEstimate().getY();
        error.setOrthogonalComponents(x, y);
        return error;
    }

    public Vector getCentripetalForceCorrection() {
        if (!useCentripetal) return new Vector();
        Vector velocities = new Vector();
        velocities.setOrthogonalComponents(drive.getPoseVelocity().getX(), drive.getPoseVelocity().getY());
        return currentGVF.centripetalForceCalculator(velocities, drive.getPoseEstimate(), obstacleList, obstacleState, MathFunctions.pose2dToPoint(guidanceVector), nabla, currentPsi, psiPrimes);
    }

    /**
     * This returns the closest pose to the robot on the Path the Follower is currently following.
     * This closest pose is calculated through a binary search method with some specified number of
     * steps to search. By default, 10 steps are used, which should be more than enough.
     *
     * @return returns the closest pose.
     */
    public Pose2d getClosestPose() {
        return closestPose;
    }

    /**
     * This sets whether or not the Follower is being used in auto or teleop.
     *
     * @param set sets auto or not
     */
    public void setAuto(boolean set) {
        auto = set;
    }

    /**
     * This returns whether the follower is at the parametric end of its current Path.
     * The parametric end is determined by if the closest Point t-value is greater than some specified
     * end t-value.
     * If running a PathChain, this returns true only if at parametric end of last Path in the PathChain.
     *
     * @return returns whether the Follower is at the parametric end of its Path.
     */
    public boolean atFunctionEnd() {
        return currentGVF.isAtFunctionEnd(drive.getPoseEstimate());
    }

    /**
     * This returns the current path number. For following Paths, this will return 0. For PathChains,
     * this will return the current path number. For holding Points, this will also return 0.
     *
     * @return returns the current path number.
     */
    public double getCurrentPathNumber() {
        if (!followingPathChain) return 0;
        return chainIndex;
    }

    /**
     * This writes out information about the various motion Vectors to the Telemetry specified.
     *
     * @param telemetry this is an instance of Telemetry or the FTC Dashboard telemetry that this
     *                  method will use to output the debug data.
     */
    public void telemetryDebug(MultipleTelemetry telemetry) {
        telemetry.addData("follower busy", isBusy());
        telemetry.addData("heading error", headingError);
        telemetry.addData("heading vector magnitude", headingVector.getMagnitude());
        telemetry.addData("corrective vector magnitude", correctiveVector.getMagnitude());
        telemetry.addData("corrective vector heading", correctiveVector.getTheta());
        telemetry.addData("translational error magnitude", getTranslationalError().getMagnitude());
        telemetry.addData("translational error direction", getTranslationalError().getTheta());
        telemetry.addData("translational vector magnitude", translationalVector.getMagnitude());
        telemetry.addData("translational vector heading", translationalVector.getMagnitude());
        telemetry.addData("centripetal vector magnitude", centripetalVector.getMagnitude());
        telemetry.addData("centripetal vector heading", centripetalVector.getTheta());
        telemetry.addData("drive error", driveError);
        telemetry.addData("drive vector magnitude", driveVector.getMagnitude());
        telemetry.addData("drive vector heading", driveVector.getTheta());
        telemetry.addData("x", getPose().getX());
        telemetry.addData("y", getPose().getY());
        telemetry.addData("heading", getPose().getHeading());
        telemetry.addData("total heading", drive.getPoseEstimate().getHeading());
        telemetry.addData("velocity X", drive.getPoseVelocity().getX());
        telemetry.addData("velocity Y", drive.getPoseVelocity().getY());
        telemetry.update();
    }

    /**
     * This writes out information about the various motion Vectors to the Telemetry specified.
     *
     * @param telemetry this is an instance of Telemetry or the FTC Dashboard telemetry that this
     *                  method will use to output the debug data.
     */
    public void telemetryDebug(Telemetry telemetry) {
        telemetryDebug(new MultipleTelemetry(telemetry));
    }

    /**
     * This returns the total number of radians the robot has turned.
     *
     * @return the total heading.
     */
    public double getTotalHeading() {
        return drive.getPoseEstimate().getHeading();
    }

}