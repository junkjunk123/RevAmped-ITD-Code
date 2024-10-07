package revAmped.components.Hardware;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Created by zwang on 2/14/2016.
 */
public class HwSwitch
    extends HwDevice
{
    private AnalogInput analog;
    private DigitalChannel digital;
    private boolean isDigital;
    private boolean flipped;
    private volatile boolean on = false;
    private volatile boolean isTouching = false;

    /**
     * initialize the switches
     * @param hardwareMap HardwareMap to get motor from
     * @param switchName name of switches
     * @param isDigital digital port or not
     */

    public HwSwitch(HardwareMap hardwareMap, String switchName, boolean isDigital) {
        this(hardwareMap, switchName, isDigital, false, false);
    }

    public HwSwitch(HardwareMap hardwareMap, String switchName, boolean isDigital, boolean flipped) {
        this(hardwareMap, switchName, isDigital, flipped, false);
    }

    public HwSwitch(HardwareMap hardwareMap, String switchName, boolean isDigital, boolean flipped, boolean startOn) {
        super(switchName);
        this.flipped = flipped;
        this.isDigital = isDigital;
        if (isDigital) {
            // get a reference to our digitalTouch object.
            digital = hardwareMap.get(DigitalChannel.class, switchName);

            // set the digital channel to input.
            digital.setMode(DigitalChannel.Mode.INPUT);
        }
        else {
            analog = hardwareMap.get(AnalogInput.class, switchName);
        }

        isTouching = isTouch();
    }

    /**
     * determines if the switch is pressed
     * @return status of the switch
     */
    public boolean isTouch () {
        if (isDigital) {
            if (flipped) {
                return digital.getState();
            } else {
                return !digital.getState();
            }
        }
        else {
            if (flipped) {
                return (analog.getVoltage() / analog.getMaxVoltage() > 0.99);
            } else {
                return (analog.getVoltage() / analog.getMaxVoltage() > 0.99);
            }
        }
    }

    public boolean isRunning() {
        return on;
    }

    public void run() {
        on = true;
    }

    public void pause() {
        on = false;
    }

    public void update() {
        if (on) {
            isTouching = isTouch();
        }
    }

    public boolean isTouching() {
        return isTouching;
    }
}
