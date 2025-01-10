package org.firstinspires.ftc.teamcode.roadrunner.drive;

import static org.firstinspires.ftc.teamcode.roadrunner.drive.DriveConstants.MAX_ACCEL;
import static org.firstinspires.ftc.teamcode.roadrunner.drive.DriveConstants.MAX_ANG_ACCEL;
import static org.firstinspires.ftc.teamcode.roadrunner.drive.DriveConstants.MAX_ANG_VEL;
import static org.firstinspires.ftc.teamcode.roadrunner.drive.DriveConstants.MAX_VEL;
import static org.firstinspires.ftc.teamcode.roadrunner.drive.DriveConstants.MOTOR_VELO_PID;
import static org.firstinspires.ftc.teamcode.roadrunner.drive.DriveConstants.RUN_USING_ENCODER;
import static org.firstinspires.ftc.teamcode.roadrunner.drive.DriveConstants.TRACK_WIDTH;
import static org.firstinspires.ftc.teamcode.roadrunner.drive.DriveConstants.encoderTicksToInches;
import static org.firstinspires.ftc.teamcode.roadrunner.drive.DriveConstants.kA;
import static org.firstinspires.ftc.teamcode.roadrunner.drive.DriveConstants.kStatic;
import static org.firstinspires.ftc.teamcode.roadrunner.drive.DriveConstants.kV;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.control.PIDCoefficients;
import com.acmerobotics.roadrunner.drive.DriveSignal;
import com.acmerobotics.roadrunner.drive.MecanumDrive;
import com.acmerobotics.roadrunner.followers.HolonomicPIDVAFollower;
import com.acmerobotics.roadrunner.followers.TrajectoryFollower;
import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.trajectory.Trajectory;
import com.acmerobotics.roadrunner.trajectory.TrajectoryBuilder;
import com.acmerobotics.roadrunner.trajectory.constraints.AngularVelocityConstraint;
import com.acmerobotics.roadrunner.trajectory.constraints.MecanumVelocityConstraint;
import com.acmerobotics.roadrunner.trajectory.constraints.MinVelocityConstraint;
import com.acmerobotics.roadrunner.trajectory.constraints.ProfileAccelerationConstraint;
import com.acmerobotics.roadrunner.trajectory.constraints.TrajectoryAccelerationConstraint;
import com.acmerobotics.roadrunner.trajectory.constraints.TrajectoryVelocityConstraint;
import com.acmerobotics.roadrunner.util.Angle;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.PinpointGyro;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Vector;
import org.firstinspires.ftc.teamcode.roadrunner.purepursuit.geometry.Point;
import org.firstinspires.ftc.teamcode.roadrunner.trajectorysequence.TrajectorySequence;
import org.firstinspires.ftc.teamcode.roadrunner.trajectorysequence.TrajectorySequenceBuilder;
import org.firstinspires.ftc.teamcode.roadrunner.trajectorysequence.TrajectorySequenceRunner;
import org.firstinspires.ftc.teamcode.roadrunner.util.LynxModuleUtil;
import org.opencv.core.Mat;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import revAmped.components.GamepadDevices.Button;
import revAmped.components.GamepadDevices.RevAmpedGamepad;

/*
 * Simple mecanum drive hardware implementation for REV hardware.
 */
@Config
public class SampleMecanumDrive extends MecanumDrive {
    public static PIDCoefficients TRANSLATIONAL_PID = new PIDCoefficients(10, 0, 0.5);
    public static PIDCoefficients HEADING_PID = new PIDCoefficients(10, 0, 0);

    public static double LATERAL_MULTIPLIER = 1.6;

    public static double VX_WEIGHT = 1;
    public static double VY_WEIGHT = 1;
    public static double OMEGA_WEIGHT = 1;

    private TrajectorySequenceRunner trajectorySequenceRunner;

    private static final TrajectoryVelocityConstraint VEL_CONSTRAINT = getVelocityConstraint(MAX_VEL, MAX_ANG_VEL, TRACK_WIDTH);
    private static final TrajectoryAccelerationConstraint ACCEL_CONSTRAINT = getAccelerationConstraint(MAX_ACCEL);

    private TrajectoryFollower follower;

    public final DcMotorEx leftFront, leftRear, rightRear, rightFront;
    private List<DcMotorEx> motors;

    private IMU imu;
    private VoltageSensor batteryVoltageSensor;
    private PinpointGyro pinpoint;

    private List<Integer> lastEncPositions = new ArrayList<>();
    private List<Integer> lastEncVels = new ArrayList<>();
    private double baseExtHeading;
    public StandardTrackingWheelLocalizer localizer;
    public volatile boolean prevVelZero = true;

    public SampleMecanumDrive(HardwareMap hardwareMap) {
        super(kV, kA, kStatic, TRACK_WIDTH, TRACK_WIDTH, LATERAL_MULTIPLIER);

        follower = new HolonomicPIDVAFollower(TRANSLATIONAL_PID, TRANSLATIONAL_PID, HEADING_PID,
                new Pose2d(0.5, 0.5, Math.toRadians(1)), 0.5);

        LynxModuleUtil.ensureMinimumFirmwareVersion(hardwareMap);

        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // TODO: adjust the names of the following hardware devices to match your configuration
//        imu = hardwareMap.get(IMU.class, "imu");
//        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
//                DriveConstants.LOGO_FACING_DIR, DriveConstants.USB_FACING_DIR));
//        imu.initialize(parameters);
        baseExtHeading = getRawExternalHeading();

        rightFront = hardwareMap.get(DcMotorEx.class, "motor_rf");
        rightRear = hardwareMap.get(DcMotorEx.class, "motor_rb");
        leftFront = hardwareMap.get(DcMotorEx.class, "motor_lf");
        leftRear = hardwareMap.get(DcMotorEx.class, "motor_lb");

        motors = Arrays.asList(leftFront, leftRear, rightRear, rightFront);

        for (DcMotorEx motor : motors) {
            MotorConfigurationType motorConfigurationType = motor.getMotorType().clone();
            motorConfigurationType.setAchieveableMaxRPMFraction(1.0);
            motor.setMotorType(motorConfigurationType);
        }

        if (RUN_USING_ENCODER) {
            setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        if (RUN_USING_ENCODER && MOTOR_VELO_PID != null) {
            setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, MOTOR_VELO_PID);
        }

        // TODO: reverse any motors using DcMotor.setDirection()
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftRear.setDirection(DcMotorSimple.Direction.REVERSE);

        List<Integer> lastTrackingEncPositions = new ArrayList<>();
        List<Integer> lastTrackingEncVels = new ArrayList<>();

        // TODO: if desired, use setLocalizer() to change the localization method
        localizer = new StandardTrackingWheelLocalizer(hardwareMap, lastTrackingEncPositions, lastTrackingEncVels);
        setLocalizer(localizer);
        //setLocalizer(new TwoWheelTrackingLocalizer(hardwareMap, this));

        trajectorySequenceRunner = new TrajectorySequenceRunner(
                follower, HEADING_PID, batteryVoltageSensor,
                lastEncPositions, lastEncVels, lastTrackingEncPositions, lastTrackingEncVels
        );
    }

    public SampleMecanumDrive(HardwareMap hardwareMap, PinpointGyro pinpoint) {
        this(hardwareMap);
        this.pinpoint = pinpoint;
    }

    public DcMotorEx getLeftFront() {
        return leftFront;
    }

    public DcMotorEx getRightFront() {
        return rightFront;
    }

    public DcMotorEx getRightRear() {
        return rightRear;
    }

    public DcMotorEx getLeftRear() {
        return leftRear;
    }

    public void addPinpoint(PinpointGyro pinpoint) {
        this.pinpoint = pinpoint;
    }

    public TrajectoryBuilder trajectoryBuilder(Pose2d startPose) {
        return new TrajectoryBuilder(startPose, VEL_CONSTRAINT, ACCEL_CONSTRAINT);
    }

    public TrajectoryBuilder trajectoryBuilder(Pose2d startPose, boolean reversed) {
        return new TrajectoryBuilder(startPose, reversed, VEL_CONSTRAINT, ACCEL_CONSTRAINT);
    }

    public TrajectoryBuilder trajectoryBuilder(Pose2d startPose, double startHeading) {
        return new TrajectoryBuilder(startPose, startHeading, VEL_CONSTRAINT, ACCEL_CONSTRAINT);
    }

    public TrajectorySequenceBuilder trajectorySequenceBuilder(Pose2d startPose) {
        return new TrajectorySequenceBuilder(
                startPose,
                VEL_CONSTRAINT, ACCEL_CONSTRAINT,
                MAX_ANG_VEL, MAX_ANG_ACCEL
        );
    }

    public void turnAsync(double angle) {
        trajectorySequenceRunner.followTrajectorySequenceAsync(
                trajectorySequenceBuilder(getPoseEstimate())
                        .turn(angle)
                        .build()
        );
    }

    public void turn(double angle) {
        turnAsync(angle);
        waitForIdle();
    }

    public void followTrajectoryAsync(Trajectory trajectory) {
        trajectorySequenceRunner.followTrajectorySequenceAsync(
                trajectorySequenceBuilder(trajectory.start())
                        .addTrajectory(trajectory)
                        .build()
        );
    }

    public void followTrajectory(Trajectory trajectory) {
        followTrajectoryAsync(trajectory);
        waitForIdle();
    }

    public void followTrajectorySequenceAsync(TrajectorySequence trajectorySequence) {
        trajectorySequenceRunner.followTrajectorySequenceAsync(trajectorySequence);
    }

    public void followTrajectorySequence(TrajectorySequence trajectorySequence) {
        followTrajectorySequenceAsync(trajectorySequence);
        waitForIdle();
    }

    public Pose2d getLastError() {
        return trajectorySequenceRunner.getLastPoseError();
    }

    public void update() {
        updatePoseEstimate();
        DriveSignal signal = trajectorySequenceRunner.update(getPoseEstimate(), getPoseVelocity());
        if (signal != null) setDriveSignal(signal);
    }

    public void waitForIdle() {
        while (!Thread.currentThread().isInterrupted() && isBusy())
            update();
    }

    public boolean isBusy() {
        return trajectorySequenceRunner.isBusy();
    }

    public void setMode(DcMotor.RunMode runMode) {
        for (DcMotorEx motor : motors) {
            motor.setMode(runMode);
        }
    }

    public DcMotor.RunMode getMode (SampleMecanumDrive drive) {
        if (leftFront.getMode() == leftRear.getMode() && leftFront.getMode() == rightFront.getMode() && leftFront.getMode() == rightRear.getMode()) {
            return leftFront.getMode();
        } else {
            return null;
        }
    }

    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior zeroPowerBehavior) {
        for (DcMotorEx motor : motors) {
            motor.setZeroPowerBehavior(zeroPowerBehavior);
        }
    }

    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior zeroPowerBehavior, DcMotorEx motor) {
        motor.setZeroPowerBehavior(zeroPowerBehavior);
    }

    public void setPIDFCoefficients(DcMotor.RunMode runMode, PIDFCoefficients coefficients) {
        PIDFCoefficients compensatedCoefficients = new PIDFCoefficients(
                coefficients.p, coefficients.i, coefficients.d,
                coefficients.f * 12 / batteryVoltageSensor.getVoltage()
        );

        for (DcMotorEx motor : motors) {
            motor.setPIDFCoefficients(runMode, compensatedCoefficients);
        }
    }

    public void setWeightedDrivePower(Pose2d drivePower) {
        Pose2d vel = drivePower;

        if (Math.abs(drivePower.getX()) + Math.abs(drivePower.getY())
                + Math.abs(drivePower.getHeading()) > 1) {
            // re-normalize the powers according to the weights
            double denom = VX_WEIGHT * Math.abs(drivePower.getX())
                    + VY_WEIGHT * Math.abs(drivePower.getY())
                    + OMEGA_WEIGHT * Math.abs(drivePower.getHeading());

            vel = new Pose2d(
                    VX_WEIGHT * drivePower.getX(),
                    VY_WEIGHT * drivePower.getY(),
                    OMEGA_WEIGHT * drivePower.getHeading()
            ).div(denom);
        }

        setDrivePower(vel);
    }

    @NonNull
    @Override
    public List<Double> getWheelPositions() {
        lastEncPositions.clear();

        List<Double> wheelPositions = new ArrayList<>();
        for (DcMotorEx motor : motors) {
            int position = motor.getCurrentPosition();
            lastEncPositions.add(position);
            wheelPositions.add(encoderTicksToInches(position));
        }
        return wheelPositions;
    }

    @Override
    public List<Double> getWheelVelocities() {
        lastEncVels.clear();

        List<Double> wheelVelocities = new ArrayList<>();
        for (DcMotorEx motor : motors) {
            int vel = (int) motor.getVelocity();
            lastEncVels.add(vel);
            wheelVelocities.add(encoderTicksToInches(vel));
        }
        return wheelVelocities;
    }

    @Override
    public void setMotorPowers(double v, double v1, double v2, double v3) {
        leftFront.setPower(v);
        leftRear.setPower(v1);
        rightRear.setPower(v2);
        rightFront.setPower(v3);
    }

    @Override
    public double getRawExternalHeading() {
        //return Angle.norm(imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));
        return 0;
    }

    @Override
    public Double getExternalHeadingVelocity() {
        return 0.0;
    }

    public static TrajectoryVelocityConstraint getVelocityConstraint(double maxVel, double maxAngularVel, double trackWidth) {
        return new MinVelocityConstraint(Arrays.asList(
                new AngularVelocityConstraint(maxAngularVel),
                new MecanumVelocityConstraint(maxVel, trackWidth)
        ));
    }

    public static TrajectoryAccelerationConstraint getAccelerationConstraint(double maxAccel) {
        return new ProfileAccelerationConstraint(maxAccel);
    }
    public void breakFollowing() {
        trajectorySequenceRunner.breakFollowing();
    }

    /**
     * positive pwrl and pwrr make the robot strafe right
     * @param pwrl leftFront, -leftRear
     * @param pwrr rightFront, -rightRear
     */

    public void setStrafePower(float pwrl,
                               float pwrr)
    {
        leftFront.setPower(pwrl);
        leftRear.setPower(-pwrl);
        rightFront.setPower(-pwrr);
        rightRear.setPower(pwrr);

    }

    /**
     * @param v leftFront
     * @param v1 leftRear
     * @param v2 rightFront
     * @param v3 rightRear
     */

    public void setPowers(double v, double v1, double v2, double v3) {
        leftFront.setPower(v);
        leftRear.setPower(v1);
        rightFront.setPower(v2);
        rightRear.setPower(v3);
    }

    /**
     * @param pwrl leftPower
     * @param pwrr rightPower
     */

    public void setPower(float pwrl,
                         float pwrr) {
        leftFront.setPower(pwrl);
        leftRear.setPower(pwrl);
        rightFront.setPower(pwrr);
        rightRear.setPower(pwrr);
    }
    public double getIMUHeading() {
        return Angle.norm(getRawExternalHeading() - baseExtHeading);
    }

    /**
     * to reset pose heading with IMU value.
     * use with risk, still need extensive testing.
     */
    public void resetWithIMUHeading() {
        this.setPoseEstimate(new Pose2d(getPoseEstimate().vec(), getIMUHeading()));
    }

    private Point smoothGamepadAngle(double x, double y, double zeroAngle) {
        if (x == 0 || y==0) {
            return new Point(x,y);
        } else if (Math.abs(y/x) < zeroAngle) {
            return new Point(x, 0);
        } else if (Math.abs(x/y) < zeroAngle) {
            return new Point(0,y);
        } else {
            return new Point(x,y);
        }
    }

    public void arcadeDrive(Gamepad gamepad1, boolean slowMode, double slowMult, double DZ, double angleZero) {
        if (Math.abs(gamepad1.left_stick_y) > DZ || Math.abs(gamepad1.left_stick_x) > DZ || Math.abs(gamepad1.right_stick_x) > DZ) {
            double x, y, rx;

            x = gamepad1.left_stick_x;
            y = gamepad1.left_stick_y;
            rx = gamepad1.right_stick_x;


            Point movementVector = smoothGamepadAngle(gamepad1.left_stick_x, gamepad1.left_stick_y, Math.tan(Math.toRadians(15)));

            if (Math.abs(y) > DZ) {
                y = -0.5 * Math.tan(movementVector.y * 1.12); // Remember, this is reversed!
            } else {
                y = 0;
            }

            if (Math.abs(x) > DZ) {
                x = 0.5 * Math.tan(movementVector.x * 1.12);
            } else {
                x = 0;
            }

            if (Math.abs(rx) > DZ) {
                rx = 0.5 * Math.tan(rx * 1.12);
            } else {
                rx = 0;
            }

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            double frontLeftPow = (y + x + rx) / denominator;
            double backLeftPow = (y - x + rx) / denominator;
            double frontRightPow = (y - x - rx) / denominator;
            double backRightPow = (y + x - rx) / denominator;

            leftFront.setPower(slowMode ? slowMult * frontLeftPow : frontLeftPow);
            leftRear.setPower(slowMode ? slowMult * backLeftPow : backLeftPow);
            rightFront.setPower(slowMode ? slowMult * frontRightPow : frontRightPow);
            rightRear.setPower(slowMode ? slowMult * backRightPow : backRightPow);
        } else {
            setPower(0f,0f);
        }
    }

    public void arcadeDrive(RevAmpedGamepad gamepad1, boolean slowMode, float slowMult, float DZ, float angleZero) {
        arcadeDrive(gamepad1, slowMode, slowMult, DZ, angleZero, 1.0f, false);
    }

    public void arcadeDrive(RevAmpedGamepad gamepad1, boolean slowMode, float slowMult, float DZ, float angleZero, float maxPower, boolean fieldCentric) {
        double x = gamepad1.left_stick_x;
        double y = gamepad1.left_stick_y;
        double rx = gamepad1.right_stick_x;
        double robotHeading;

        if (Math.abs(y) > DZ || Math.abs(x) > DZ || Math.abs(rx) > DZ) {
            Point movementVector = smoothGamepadAngle(x, y, angleZero);

            if (Math.abs(y) > DZ) {
                y = -0.5 * Math.tan(movementVector.y * 1.12); // Remember, this is reversed!
            } else {
                y = 0;
            }

            if (Math.abs(x) > DZ) {
                x = 0.5 * Math.tan(movementVector.x * 1.12);
            } else {
                x = 0;
            }

            if (Math.abs(rx) > DZ) {
                rx = 0.5 * Math.tan(rx * 1.12);
            } else {
                rx = 0;
            }

            if (fieldCentric) {
                assert pinpoint != null;
                robotHeading = pinpoint.getHeading();

                double rotx = x * Math.cos(-robotHeading) - y * Math.sin(-robotHeading);
                double roty = x * Math.sin(-robotHeading) + y * Math.cos(robotHeading);
                x = rotx;
                y = roty;
            }

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            double frontLeftPow = (y + x + rx) / denominator;
            double backLeftPow = (y - x + rx) / denominator;
            double frontRightPow = (y - x - rx) / denominator;
            double backRightPow = (y + x - rx) / denominator;

            double highestPower = Math.max(Math.max(frontLeftPow, backLeftPow), Math.max(frontRightPow, backRightPow));

            if (highestPower > maxPower) {
                frontLeftPow *= maxPower / highestPower;
                frontRightPow *= maxPower / highestPower;
                backRightPow *= maxPower / highestPower;
                backLeftPow *= maxPower / highestPower;
            }

            if (slowMode) {
                frontLeftPow *= slowMult;
                frontRightPow *= slowMult;
                backRightPow *= slowMult;
                backLeftPow *= slowMult;
            }

            setPowers(frontLeftPow, backLeftPow, frontRightPow, backRightPow);
            prevVelZero = false;
        } else if (!prevVelZero){
            setPowers(0,0,0,0);
            prevVelZero = true;
        }
    }

    public void arcadeDrive (Gamepad gamepad1, boolean slowMode, double DZ) {
        arcadeDrive(gamepad1, slowMode, 0.5, DZ);
    }

    public void arcadeDrive (Gamepad gamepad1, boolean slowMode, double DZ, double angleZero) {
        arcadeDrive(gamepad1, slowMode, 0.5, DZ, angleZero);
    }

    public void tankDrive(Gamepad gamepad1, boolean slowMode, float slowMult, double DZ) {
        float x1 = gamepad1.left_stick_x;
        float y1 = -gamepad1.left_stick_y;
        float x2 = gamepad1.right_stick_x;
        float y2 = -gamepad1.right_stick_y;

        x1 = Button.scaleInput(x1);
        x2 = Button.scaleInput(x2);
        y1 = Button.scaleInput(y1);
        y2 = Button.scaleInput(y2);

        // drive
        if (slowMode) {
            x1 = Range.clip(x1 * slowMult, -1f, 1f);
            x2 = Range.clip(x2 * slowMult, -1f, 1f);
            y1 = Range.clip(y1 * slowMult, -1f, 1f);
            y2 = Range.clip(y2 * slowMult, -1f, 1f);
        }

        //strafe
        boolean b = Math.abs(y1) < Math.abs(x1);
        boolean b1 = Math.abs(y2) < Math.abs(x2);
        if ((b && b1) || (b && x2 == 0) || (b1 && x1 == 0)) {
            if (Math.abs(x1) >= DZ || Math.abs(x2) >= DZ) {
                float avg = (x1 + x2) / 2f;
                setStrafePower(avg, avg);
            } else {
                setPower(0f,0f);
            }
        }

        //straight tank and turning
        else {
            if (Math.abs(y1) >= DZ || Math.abs(y2) >= DZ) {
                setPower(y1, y2);
            } else {
                setPower(0f,0f);
            }
        }
    }

    public void tankDrive(Gamepad gamepad1, boolean slowMode, double DZ) {
        tankDrive(gamepad1, slowMode, 0.5f, DZ);
    }

    public Vector getVelocityVector() {
        Pose2d getVelocity = getPoseVelocity();
        if (getVelocity != null) {
            return new Vector(Math.sqrt(Math.pow(getVelocity.getX(),2)+Math.pow(getVelocity.getY(),2)),Math.atan(getVelocity.getY()/getVelocity.getX()));
        } else return new Vector();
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

    /**
     * @param driveangle the direction of drive, field-centric
     * @param turn the targetHeading
     */

    public void driveInDirectionWhileTurn(double driveangle, double turn) {
        Pose2d currentPos = getPoseEstimate();
        double theta = currentPos.getHeading() - driveangle;
        float sin, cos, max;
        double leftfront, leftrear, rightfront, rightrear;

        sin = (float) Math.sin(theta - Math.PI/4);
        cos = (float) Math.cos(theta - Math.PI/4);
        max = Math.max(Math.abs(sin),Math.abs(cos));

        if (turn > 0) {
            leftfront = cos / max + turn;
            leftrear = sin / max + turn;
            rightfront = sin / max - turn;
            rightrear = sin / max - turn;

            leftfront /= 1+Math.abs(turn);
            leftrear /= 1+Math.abs(turn);
            rightfront /= 1+Math.abs(turn);
            rightrear /= 1+Math.abs(turn);

            setPowers(leftfront,leftrear,rightfront,rightrear);
        } else {
            leftfront = cos / max - turn;
            leftrear = sin / max - turn;
            rightfront = sin / max + turn;
            rightrear = sin / max + turn;

            leftfront /= 1+Math.abs(turn);
            leftrear /= 1+Math.abs(turn);
            rightfront /= 1+Math.abs(turn);
            rightrear /= 1+Math.abs(turn);

            setPowers(leftfront,leftrear,rightfront,rightrear);
        }
    }

    /**
     * @param targetPos the target position
     * @param searchRadius the cartesian distance error tolerance
     * @param headingThreshold the heading error tolerance
     */
    public void driveToPose(Pose2d targetPos, double searchRadius, double headingThreshold) {
        double deltaX = targetPos.getX() - getPoseEstimate().getX();
        double deltaY = targetPos.getY() - getPoseEstimate().getY();

        double driveangle = Math.atan2(deltaY,deltaX);

        double theta = getPoseEstimate().getHeading() - driveangle;
        float sin, cos, max;
        double turn = AngleWrap(targetPos.getHeading() - getPoseEstimate().getHeading());
        double leftfront, leftrear, rightfront, rightrear;

        while (Math.sqrt(Math.pow(getPoseEstimate().getX()-targetPos.getX(),2)+Math.pow(getPoseEstimate().getY()-targetPos.getY(),2)) < searchRadius) {
            sin = (float) Math.sin(theta - Math.PI/4);
            cos = (float) Math.cos(theta - Math.PI/4);
            max = Math.max(Math.abs(sin),Math.abs(cos));

            if (turn > 0) {
                leftfront = cos / max + turn;
                leftrear = sin / max + turn;
                rightfront = sin / max - turn;
                rightrear = sin / max - turn;

                leftfront /= 1+Math.abs(turn);
                leftrear /= 1+Math.abs(turn);
                rightfront /= 1+Math.abs(turn);
                rightrear /= 1+Math.abs(turn);

                setPowers(leftfront,leftrear,rightfront,rightrear);
            } else {
                leftfront = cos / max - turn;
                leftrear = sin / max - turn;
                rightfront = sin / max + turn;
                rightrear = sin / max + turn;

                leftfront /= 1+Math.abs(turn);
                leftrear /= 1+Math.abs(turn);
                rightfront /= 1+Math.abs(turn);
                rightrear /= 1+Math.abs(turn);

                setPowers(leftfront,leftrear,rightfront,rightrear);
            }
        }

        while (Math.abs(targetPos.getHeading() - getPoseEstimate().getHeading()) < headingThreshold) {
            if (theta > 0) {
                setPowers(-1,-1,1,1);
            } else {
                setPowers(1,1,-1,-1);
            }
        }

        setPowers(0,0,0,0);
    }

    public void driveForward(float speed) {
        setPower(speed,speed);
    }

    public void driveBackward(float speed) {
        setPower(-speed, -speed);
    }

    public void driveLeft(float speed) {
        setStrafePower(-speed, -speed);
    }

    public void driveRight(float speed) {
        setStrafePower(speed, speed);
    }

    public  void driveForwardRotation(float speed, float rotation){
        setPower(speed + (rotation*speed), speed - (rotation*speed));
    }
    public  void driveBackwardRotation(float speed, float rotation){
        setPower(-speed + (rotation*speed), -speed - (rotation*speed));
    }
    public  void driveLeftRotation(float speed, float rotation){
        setPowers(-speed + (rotation*speed), speed -((rotation*speed)), speed + ((rotation*speed)), -speed - ((rotation*speed)));
    }
    public  void driveRightRotation(float speed, float rotation){
        setPowers(speed + (rotation*speed), -speed + (rotation*speed) , - speed - (rotation*speed), speed - (rotation*speed));
    }
    public void rotate(float x,float rotation, float speed){
        setPowers((rotation*speed), (rotation*speed), -(rotation*speed), -(rotation*speed));
    }

    public void teleopStop() {
        setPowers(0,0,0,0);
        prevVelZero = true;
    }
}
