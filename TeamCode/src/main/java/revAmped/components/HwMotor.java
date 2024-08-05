package revAmped.components;

import static com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_USING_ENCODER;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior;

import com.kuriosityrobotics.shuttle.Duration;
import com.kuriosityrobotics.shuttle.Instant;
import com.kuriosityrobotics.shuttle.PreemptibleLock;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.concurrent.TimeoutException;

/**
 * Created by zwang on 2/7/2016.
 */
public class HwMotor
    extends HwDevice {

    private final DcMotorEx motor;
    private volatile int encoderBase = 0;

    final PreemptibleLock lock = new PreemptibleLock();

    /**
     * initialize the motor
     * @param hardwareMap HardwareMap to get motor from
     * @param id name of motor
     * @param direction direction of motor
     */
    public HwMotor (HardwareMap hardwareMap,
                    String id,
                    DcMotor.Direction direction)
            throws IllegalArgumentException
    {
        this(hardwareMap,
             id,
             direction,
             RUN_USING_ENCODER);
    }

    /**
     * initialize the motor
     * @param hardwareMap HardwareMap to get motor from
     * @param id name of motor
     * @param direction direction of motor
     * @param runMode runMode of motor
     */
    public HwMotor (HardwareMap hardwareMap,
                    String id,
                    DcMotor.Direction direction,
                    DcMotor.RunMode runMode)
        throws IllegalArgumentException
    {
        super(id);
        this.motor = hardwareMap.get(DcMotorEx.class, id);
        this.motor.setDirection(direction);
        this.motor.setMode(runMode);
        this.motor.setZeroPowerBehavior(ZeroPowerBehavior.BRAKE);
    }

    public DcMotor getMotor () {
       return motor;
   }

    /**
     * set motor power
     * @param power power to set the motor to
     */
    public void setPower(float power) {
        motor.setPower(power);
    }

    /**
     * @return motor power
     */
    public float getPower() {
        return (float) motor.getPower();
    }

    /**
     * set motor power to float
     */
    public void setZeroPowerBehavior(ZeroPowerBehavior behavior) {
        motor.setZeroPowerBehavior(behavior);
    }

    /**
     * @return if power float
     */
    public ZeroPowerBehavior getZeroPowerBehavior() {
        return motor.getZeroPowerBehavior();
    }

    /**
     * @return if motor is busy
     */
    public boolean isBusy() {
        return motor.isBusy();
    }

    /**
     * @return motor encoder value
     */
    public int getCurrentPosition() {
        return motor.getCurrentPosition() - encoderBase;
    }

    /**
     * reset the motor encoder value
     */
    public void resetPosition() {
        resetPosition(0);
    }

    /**
     * update the motor encoder base to reset the encoder
     */
    public void resetPosition(int position) {
        encoderBase = motor.getCurrentPosition() - position;
    }

    /**
     * set the motor runMode
     * @param runMode motor mode
     */
    public void setMode(DcMotor.RunMode runMode) {
        motor.setMode(runMode);
    }

    /**
     * get the motor run mode
     * @return run mode of motor
     */
    public DcMotor.RunMode getMode() {
        return motor.getMode();
    }

    /**
     * set the motor target position
     * @param position target position
     */
    public void setTargetPosition(int position) {
        motor.setTargetPosition(encoderBase + position);
    }

    /**
     * get the current encoder target position
     * @return current encoder target position
     */
    public int getTargetPosition() {
        return motor.getTargetPosition() - encoderBase;
    }


    public void runToPositionSynchronous (int targetPosition, int distanceFromTarget, Duration timeout) throws InterruptedException, TimeoutException {
        lock.lockInterruptibly();
        try {
            motor.setTargetPosition(targetPosition);
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motor.setPower(1f);

            Instant startTime = Instant.now();
            while (!isMotorReached(distanceFromTarget)) {
                if (Instant.now().since(startTime).isGreaterThan(timeout))
                    throw new TimeoutException("Timed out: did not finish within " + timeout.toSeconds() + " seconds.");

                Thread.sleep(30);
            }

        } finally {
            lock.unlock();
        }
    }

    public void runToPositionSynchronous (int targetPosition, Duration timeout) throws InterruptedException, TimeoutException {
        runToPositionSynchronous(targetPosition, 0, timeout);
    }

    public void runToPositionWithMinTargetBlocking (int targetPosition, Duration timeout, int continuePosition) throws InterruptedException, TimeoutException {
       if (motor.getCurrentPosition() < continuePosition) {runToPositionSynchronous(continuePosition, 0, timeout);}
        runToPosition(targetPosition);
    }

    public void runToPositionWithDistToTargetBlocking (int targetPosition, Duration timeout, int continuePosition) throws InterruptedException, TimeoutException {
        if (Math.abs(motor.getCurrentPosition() - targetPosition) < Math.abs(continuePosition - targetPosition)) {
            runToPositionSynchronous((int) (targetPosition-continuePosition*Math.signum(targetPosition - motor.getCurrentPosition())), 0, timeout);
        }
        runToPosition(targetPosition);
    }

    public boolean isMotorReached (int distanceFromTarget) {
        if (Math.abs(motor.getCurrentPosition() - motor.getTargetPosition()) <= distanceFromTarget) {
            return true;
        } else {
            return false;
        }
    }

    public void runToPosition (int targetPosition) {
        motor.setTargetPosition(targetPosition);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor.setPower(1f);
    }

    public void runToInit (int init, HwSwitch limitSwitch, boolean switchValuesNotInverted) throws InterruptedException {
        runToPosition(init);

        if (switchValuesNotInverted) {
            while (!limitSwitch.isTouch()) {
                Thread.sleep(30);
            }
        } else {
            while (limitSwitch.isTouch()) {
                Thread.sleep(30);
            }
        }
    }

    public void runToInitSynchronously (int init, HwSwitch limitSwitch, boolean switchValuesNotInverted, Duration timeout) throws InterruptedException, TimeoutException {
        lock.lockInterruptibly();
        try {
            runToPosition(init);

            Instant startTime = Instant.now();
            while (!limitSwitch.isTouch()) {
                if (Instant.now().since(startTime).isGreaterThan(timeout))
                    throw new TimeoutException("Timed out: did not finish within " + timeout.toSeconds() + " seconds.");

                Thread.sleep(30);
            }

        } finally {
            lock.unlock();
        }
    }

    public void runToInitWithoutEncoder (HwSwitch limitSwitch, boolean switchValuesNotInverted) throws InterruptedException {
        motor.setPower(-1f);

        if (switchValuesNotInverted) {
            while (!limitSwitch.isTouch()) {
                Thread.sleep(30);
            }
        } else {
            while (limitSwitch.isTouch()) {
                Thread.sleep(30);
            }
        }
    }

    public void runToInitWithoutEncoderSynchronous (HwSwitch limitSwitch, boolean switchValuesNotInverted, Duration timeout) throws InterruptedException, TimeoutException{
        lock.lockInterruptibly();
        try {
            motor.setPower(-1f);

            Instant startTime = Instant.now();
            while (!limitSwitch.isTouch()) {
                if (Instant.now().since(startTime).isGreaterThan(timeout))
                    throw new TimeoutException("Timed out: did not finish within " + timeout.toSeconds() + " seconds.");

                Thread.sleep(30);
            }

        } finally {
            lock.unlock();
        }
    }

    public double getVelocity() {
        return motor.getVelocity();
    }

    public double getAngularVelocityRadians() {
        return motor.getVelocity(AngleUnit.RADIANS);
    }

    public double getAngularVelocityDegrees() {
        return motor.getVelocity(AngleUnit.DEGREES);
    }

    public double getCurrentAmps() {
        return motor.getCurrent(CurrentUnit.AMPS);
    }

    public PIDFCoefficients getPIDFCoefficients(DcMotorEx.RunMode runMode) {
        return motor.getPIDFCoefficients(runMode);
    }

    public void setPIDFCoefficients(DcMotorEx.RunMode runMode, PIDFCoefficients coefficients) {
        motor.setPIDFCoefficients(runMode, coefficients);
    }

    public void setVelocityPIDFCoefficients(double P, double I, double D, double F) {
        motor.setVelocityPIDFCoefficients(P, I, D, F);
    }

    public void setTargetPositionTolerance(int tolerance) {
        motor.setTargetPositionTolerance(tolerance);
    }

    public double getTargetPositionTolerance() {
        return motor.getTargetPositionTolerance();
    }

    public void setPositionPCoefficient(double p) {
        motor.setPositionPIDFCoefficients(p);
    }
}
