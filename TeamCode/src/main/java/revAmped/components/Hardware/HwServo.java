package revAmped.components.Hardware;

import com.kuriosityrobotics.shuttle.Duration;
import com.kuriosityrobotics.shuttle.Instant;
import com.kuriosityrobotics.shuttle.PreemptibleLock;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import java.util.Optional;
import java.util.concurrent.TimeoutException;

/**
 * Created by zwang on 2/7/2016.
 */
public class HwServo
    extends HwDevice {

    private final ServoImplEx servo;
    private static final float axonMaxSpeed = 2.9f;
    private static final float axonMiniSpeed = 3.03f;
    private static final float axonMicroSpeed = 4.44f;

    float initialPosition;
    private volatile float position;

    private Double previousServoPosition = null;
    private Instant movementStartTime = null;

    private float speed = 0f;

    private final PreemptibleLock lock = new PreemptibleLock();

    /**
     * initialize servos
     * @param hardwareMap HardwareMap to get servos from
     * @param id name of servo
     * @param initialPosition starting servo position
     * @throws IllegalArgumentException exception
     */
    public HwServo(HardwareMap hardwareMap,
                   String id,
                   float initialPosition, double speed)
        throws IllegalArgumentException
    {
        super(id);
        this.initialPosition = initialPosition;
        position = initialPosition;
        this.servo = hardwareMap.get(ServoImplEx.class, id);
        this.servo.setPosition(initialPosition);
    }

    public HwServo (HardwareMap hardwareMap,
                    String id,
                    float initialPosition) {
        this(hardwareMap, id, initialPosition, 2.9f);
    }

    /**
     * get servo
     * @return current servo
     */
    public ServoImplEx getServo() {
        return servo;
    }

    /**
     * get servo position
     * @return current servo position
     */
    public float getPosition() {
        return (float)servo.getPosition();
    }

    public float getPositionFaster() {
        return position;
    }

    public void setPositionFaster(float position) {
        if (this.position != position) {
            setPosition(position);
        }
    }

    public void setPositionFaster(double position) {
        setPositionFaster((float) position);
    }

    /**
     * set servo position
     * @param position position to set servo to
     */
    public void setPosition(float position) {
        servo.setPosition(position);
        this.position = position;
    }

    public void setPosition(double position) {
        setPosition((float) position);
    }

    /**
     * get servo initial position
     * @return initial servo position
     */
    public float getInitialPosition() {
        return initialPosition;
    }

    /**
     * set servo to initial position
     */

    public float getSpeed() {return speed;}

    public void setMaxSpeed(float speed) {this.speed = speed;}

    private Optional<Double> getServoPositionWhileMotion(double targetPosition) {
        Instant now = Instant.now();

        Duration movementDuration = estimateTimeToPosition(targetPosition);

        Instant movementEndTime = movementStartTime.add(movementDuration);
        if (now.isAfter(movementEndTime))
            return Optional.of(targetPosition);
        else
            return Optional.of(previousServoPosition + now.since(movementStartTime).toSeconds() * speed * Math.signum(targetPosition - previousServoPosition));
    }

    /**
     * @param startPosition position before rotation (0 to 1)
     * @param targetPosition position after rotation (0 to 1)
     * @param startTime time in nanoseconds at start of rotation
     * @return currentposition estimate
     */

    public double getServoPositionDuringMotion(double startPosition, double targetPosition, double startTime) {
        return Math.signum(targetPosition - startPosition) * speed * (System.nanoTime() - startTime) * Math.pow(10,-9) + startPosition;
    }

    public double millisecondsToPosition(double startPosition, double targetPosition) {
        return Math.abs(targetPosition - startPosition)/(speed-0.15)*1000; //-0.15 is to combat undershooting
    }

    public double millisecondsToPosition(double startPosition, double targetPosition, double speed) {
        return Math.abs(targetPosition - startPosition)/(speed-0.15)*1000; //-0.15 is to combat undershooting
    }

    private Duration estimateTimeToPosition(double targetServoPosition) {
        double previousPosition;
        if (previousServoPosition == null) {
            double leftSideDistance = Math.abs(targetServoPosition - 0);
            double rightSideDistance = Math.abs(targetServoPosition - 1.0);

            previousPosition = leftSideDistance > rightSideDistance ? 0 : 1.0;
        } else {
            previousPosition = previousServoPosition;
        }

        return Duration.ofSeconds(Math.abs(targetServoPosition - previousPosition) / 415);
    }

    private void setTargetServoPosition0(double targetPosition) {
        conservativelySetPreviousPosition(targetPosition);

        if (targetPosition < 0 - 1e-6 || targetPosition > 1 + 1e-6)
            throw new IllegalArgumentException("Servo position out of range: " + targetPosition);

        this.movementStartTime = Instant.now();
        setPosition(targetPosition);
    }

    private void conservativelySetPreviousPosition(double targetPosition) {
        Optional<Double> currentPosition = getServoPositionWhileMotion(targetPosition);
        this.previousServoPosition = currentPosition.orElseGet(() -> { // we don't know where the Servo is;  be conservative
            // there are two worst cases:  the current Servo is at the start of its range, and the current Servo at the end.
            // Find the longest-running of the two, given the target position
            double leftSideDistance = Math.abs(targetPosition - 0);
            double rightSideDistance = Math.abs(targetPosition - 1.0);

            return leftSideDistance > rightSideDistance ? 0 : 1.0;
        });
    }

    public void setPositionSynchronously(float position) throws InterruptedException {
        lock.lockInterruptibly();
        try {
            setTargetServoPosition0((double) position);
            Thread.sleep(estimateTimeToPosition((double) position).toMillis());
        } finally {
            lock.unlock();
        }
    }

    public void setPositionSynchronouslyWithVoltageSensor(float position, AnalogInput voltageSensor, float targetVoltage, boolean overTargetWanted, Duration timeout) throws InterruptedException, TimeoutException {
        lock.lockInterruptibly();
        try {
            setPosition(position);

            Instant startTime = Instant.now();
            while (!isServoReached(voltageSensor, targetVoltage, overTargetWanted)) {
                if (Instant.now().since(startTime).isGreaterThan(timeout))
                    throw new TimeoutException("Timed out: did not finish within " + timeout.toSeconds() + " seconds.");

                Thread.sleep(30);
            }

        } finally {
            lock.unlock();
        }
    }

    public boolean isServoReached(AnalogInput voltageSensor, float targetVoltage, boolean overTargetWanted) {
        if (overTargetWanted) {
            if (voltageSensor.getVoltage() >= targetVoltage) {
                return true;
            } else {
                return false;
            }
        } else {
            if (voltageSensor.getVoltage() <= targetVoltage) {
                return true;
            } else {
                return false;
            }
        }
    }

    public void getDirection() {
        servo.getDirection();
    }

    public PwmControl.PwmRange getPWMRange() {
        return servo.getPwmRange();
    }

    public void setPWMRange(PwmControl.PwmRange range) {
        servo.setPwmRange(range);
    }

    public boolean isPWMEnabled() {
        return servo.isPwmEnabled();
    }

    public void setPWMDisable() {
        servo.setPwmDisable();
    }

    public void setPWMEnable(){
        servo.setPwmEnable();
    }
}