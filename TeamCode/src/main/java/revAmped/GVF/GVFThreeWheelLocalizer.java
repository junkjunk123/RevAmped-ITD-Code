package revAmped.GVF;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.localization.ThreeTrackingWheelLocalizer;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.roadrunner.drive.AutoSensors;
import org.firstinspires.ftc.teamcode.roadrunner.drive.KalmanFilter;
import org.firstinspires.ftc.teamcode.roadrunner.util.Encoder;

import java.util.Arrays;
import java.util.List;

import revAmped.config.CenterStageConstants;

/*
 * Sample tracking wheel localizer implementation assuming the standard configuration:
 *
 *    /--------------\
 *    |     ____     |
 *    |     ----     |
 *    | ||        || |
 *    | ||        || |
 *    |              |
 *    |              |
 *    \--------------/
 *
 */
@Config
public class GVFThreeWheelLocalizer extends ThreeTrackingWheelLocalizer {
    public static double TICKS_PER_REV = 1440;
    public static double WHEEL_RADIUS = 0.689; // in 35mm omni wheels?
    public static double GEAR_RATIO = 1; // output (wheel) speed / input (encoder) speed

    public static double LATERAL_DISTANCE = 14.44; // in; distance between the left and right wheels
    public static double FORWARD_OFFSET = -0.5; // in; offset of the lateral wheel

    public Encoder leftEncoder, rightEncoder, frontEncoder;
    public static double X_MULTIPLIER = 1.018997; // Multiplier in the X direction
    public static double Y_MULTIPLIER = 1.019126; // Multiplier in the Y direction
    public static boolean left_sensor_x = false, right_sensor_x = false, back_sensor_x = false, front_sensor_x = false,
            left_sensor_y = false, right_sensor_y = false, back_sensor_y = false, front_sensor_y = false;
    public static List<Integer> lastEncPositions, lastEncVels;
    public static double leftPosVal, rightPosVal, frontPosVal;
    private double distance;
    private Pose2d currentpos;
    public static double currentHeading;
    public static AutoSensors sensors;
    public KalmanFilter leftFilter, rightFilter, frontFilter;

    public GVFThreeWheelLocalizer(HardwareMap hardwareMap, List<Integer> lastTrackingEncPositions, List<Integer> lastTrackingEncVels) {
        super(Arrays.asList(
                new Pose2d(0, LATERAL_DISTANCE / 2, 0), // left
                new Pose2d(0, -LATERAL_DISTANCE / 2, 0), // right
                new Pose2d(FORWARD_OFFSET, 0, Math.toRadians(90)) // front
        ));

        lastEncPositions = lastTrackingEncPositions;
        lastEncVels = lastTrackingEncVels;

        leftEncoder = new Encoder(hardwareMap.get(DcMotorEx.class, "motor_lf"));
        rightEncoder = new Encoder(hardwareMap.get(DcMotorEx.class, "motor_rf"));
        frontEncoder = new Encoder(hardwareMap.get(DcMotorEx.class, "motor_lb"));

        // TODO: reverse any encoders using Encoder.setDirection(Encoder.Direction.REVERSE)
        leftEncoder.setDirection(Encoder.Direction.REVERSE);
        leftFilter = new KalmanFilter(0.4, 0.1);
        rightFilter = new KalmanFilter(0.4, 0.1);
        frontFilter = new KalmanFilter(0.4, 0.1);
    }

    public static void setSensors(AutoSensors ksensors) {
        sensors = ksensors;
    }

    public static double encoderTicksToInches(double ticks) {
        return WHEEL_RADIUS * 2 * Math.PI * GEAR_RATIO * ticks / TICKS_PER_REV;
    }

    public double deltaEncoderLeft() {
        int leftPos = leftEncoder.getCurrentPosition();
        int oldLeftPos = lastEncPositions.get(0);
        return encoderTicksToInches(leftPos - oldLeftPos);
    }

    public  double deltaEncoderFront() {
        int frontPos = frontEncoder.getCurrentPosition();
        int oldFrontPos = lastEncPositions.get(2);
        return encoderTicksToInches(frontPos - oldFrontPos);
    }

    public  double deltaEncoderRight() {
        int rightPos = rightEncoder.getCurrentPosition();
        int oldRightPos = lastEncPositions.get(1);
        return encoderTicksToInches(rightPos - oldRightPos);
    }
    @NonNull
    @Override
    public List<Double> getWheelPositions() {
        int leftPos = leftEncoder.getCurrentPosition();
        int rightPos = rightEncoder.getCurrentPosition();
        int frontPos = frontEncoder.getCurrentPosition();

        leftPosVal = encoderTicksToInches(leftPos) * X_MULTIPLIER;
        rightPosVal = encoderTicksToInches(rightPos) * X_MULTIPLIER;
        frontPosVal = encoderTicksToInches(frontPos) * Y_MULTIPLIER;

        currentpos = getPoseEstimate();
        currentHeading = currentpos.getHeading();

        if (left_sensor_x) {
            leftPosVal = leftFilter.filter(lastEncPositions.get(0) * X_MULTIPLIER,
                    leftPosVal, sensors.leftdistance * Math.max(Math.abs(Math.cos(currentHeading)), Math.abs(Math.sin(currentHeading))));
            rightPosVal = rightFilter.filter(lastEncPositions.get(1) * X_MULTIPLIER,
                    rightPosVal, sensors.leftdistance * Math.max(Math.abs(Math.cos(currentHeading)), Math.abs(Math.sin(currentHeading))));
        }

        if (right_sensor_x) {
            leftPosVal = leftFilter.filter(lastEncPositions.get(0) * X_MULTIPLIER,
                    leftPosVal, sensors.rightdistance * Math.max(Math.abs(Math.cos(currentHeading)), Math.abs(Math.sin(currentHeading))));
            rightPosVal = rightFilter.filter(lastEncPositions.get(1) * X_MULTIPLIER,
                    rightPosVal, 73 - (sensors.rightdistance+ CenterStageConstants.distance_right_y) * Math.max(Math.abs(Math.cos(currentHeading)), Math.abs(Math.sin(currentHeading))));
        }

        if (left_sensor_y) {
            frontPosVal = frontFilter.filter(lastEncPositions.get(2) * Y_MULTIPLIER,
                    frontPosVal, sensors.leftdistance * Math.max(Math.abs(Math.cos(currentHeading)), Math.abs(Math.sin(currentHeading))));
        }

        if (right_sensor_y) {
            frontPosVal = frontFilter.filter(lastEncPositions.get(2) * Y_MULTIPLIER,
                    frontPosVal, sensors.rightdistance * Math.max(Math.abs(Math.cos(currentHeading)), Math.abs(Math.sin(currentHeading))));
        }

        if (back_sensor_x) {
            leftPosVal = leftFilter.filter(lastEncPositions.get(0) * X_MULTIPLIER,
                    leftPosVal, sensors.backdistance * Math.max(Math.abs(Math.cos(currentHeading)), Math.abs(Math.sin(currentHeading))));
            rightPosVal = rightFilter.filter(lastEncPositions.get(1) * X_MULTIPLIER,
                    rightPosVal, sensors.backdistance * Math.max(Math.abs(Math.cos(currentHeading)), Math.abs(Math.sin(currentHeading))));
        }

        if (back_sensor_y) {
            frontPosVal = frontFilter.filter(lastEncPositions.get(2) * Y_MULTIPLIER,
                    frontPosVal, sensors.backdistance * Math.max(Math.abs(Math.cos(currentHeading)), Math.abs(Math.sin(currentHeading))));
        }

        if (front_sensor_x) {
            leftPosVal = leftFilter.filter(lastEncPositions.get(0) * X_MULTIPLIER,
                    leftPosVal, sensors.frontdistance * Math.max(Math.abs(Math.cos(currentHeading)), Math.abs(Math.sin(currentHeading))));
            rightPosVal = rightFilter.filter(lastEncPositions.get(1) * X_MULTIPLIER,
                    rightPosVal, sensors.frontdistance * Math.max(Math.abs(Math.cos(currentHeading)), Math.abs(Math.sin(currentHeading))));
        }

        if (front_sensor_y) {
            frontPosVal = frontFilter.filter(lastEncPositions.get(2) * Y_MULTIPLIER,
                    frontPosVal, sensors.frontdistance * Math.max(Math.abs(Math.cos(currentHeading)), Math.abs(Math.sin(currentHeading))));
        }

        lastEncPositions.clear();
        lastEncPositions.add(leftPos);
        lastEncPositions.add(rightPos);
        lastEncPositions.add(frontPos);

        return Arrays.asList(leftPosVal, rightPosVal, frontPosVal);
    }

    @NonNull
    @Override
    public List<Double> getWheelVelocities() {
        int leftVel = (int) leftEncoder.getCorrectedVelocity();
        int rightVel = (int) rightEncoder.getCorrectedVelocity();
        int frontVel = (int) frontEncoder.getCorrectedVelocity();

        lastEncVels.clear();
        lastEncVels.add(leftVel);
        lastEncVels.add(rightVel);
        lastEncVels.add(frontVel);

        return Arrays.asList(
                encoderTicksToInches(leftVel) * X_MULTIPLIER,
                encoderTicksToInches(rightVel) * X_MULTIPLIER,
                encoderTicksToInches(frontVel) * Y_MULTIPLIER
        );
    }
}
