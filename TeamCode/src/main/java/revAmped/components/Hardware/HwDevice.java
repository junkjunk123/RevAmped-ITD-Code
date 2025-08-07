package revAmped.components.Hardware;

import androidx.annotation.NonNull;

/**
 * Interface representing a hardware device.
 */
public interface HwDevice {

    /**
     * Gets the hardware device ID.
     * @return the hardwareMap name for the device
     */
    String getId();

    /**
     * Updates the hardware device
     */
    void update();

    interface Sensor<T> extends HwDevice {
        /**
         * Gets the current reading from the sensor.
         * @return the current reading
         */
        T getReading();
    }

    interface Servo extends HwDevice {
        /**
         * Sets the position of the servo.
         * @param position the position to set
         */
        void setPosition(float position);

        /**
         * Gets the current position of the servo.
         * @return the current position
         */
        float getPosition();
    }

    interface Motor extends HwDevice {
        /**
         * Sets the power of the motor.
         * @param power the power to set
         */
        void setPower(float power);

        /**
         * Gets the current power of the motor.
         * @return the current power
         */
        float getPower();
    }

    default String getType() {
        if (this instanceof Sensor) {
            return "Sensor";
        } else if (this instanceof Servo) {
            return "Servo";
        } else if (this instanceof Motor) {
            return "Motor";
        } else {
            return "Unknown";
        }
    }
}
