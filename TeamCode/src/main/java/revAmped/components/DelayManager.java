package revAmped.components;

import com.qualcomm.robotcore.hardware.AnalogInput;

import java.util.ArrayList;

import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwSwitch;
import revAmped.components.Hardware.HwVoltageSensor;

public class DelayManager {
    private ArrayList<Delay> delays = new ArrayList<>();
    private ArrayList<OffsetDelay> offsetDelays = new ArrayList<>();
    private ArrayList<Delay> finishedDelays = new ArrayList<>();

    public void addDelay(Delay delay) {
        delays.add(delay);
    }

    public void addOffsetDelay(OffsetDelay offsetDelay) {offsetDelays.add(offsetDelay);}

    public void removeOffsetDelay(OffsetDelay offsetDelay) {offsetDelays.remove(offsetDelay);}

    public void finishOffsetDelay(OffsetDelay offsetDelay) {offsetDelay.getDelay().run();}

    public void removeDelay(Delay delay) {
        delays.remove(delay);
    }

    public void removeLastDelay(Delay delay) {removeDelay(delays.get(delays.size() - 1));}

    public void finishDelay(Delay delay) {delay.run();}

    /**
     * @param timeCondition the amount of time we want to elapse before the action occurs
     * @param action the action we want performed
     */
    public void addDelay(long timeCondition, Runnable action) {
        delays.add(new TimeDelay(timeCondition, action));
    }

    /**
     * @param slides the slide motor
     * @param threshold the encoder value we are targetting
     * @param greater do we want greater than the target to execute the action - else false if we want it less than the target
     * @param action the action we want performed
     */
    public void addDelay (HwMotor slides, int threshold, boolean greater, Runnable action) {
        delays.add(new SlideEncoderDelay(slides, threshold, greater, action));
    }

    /**
     * @param voltageSensor the voltage sensor
     * @param threshold the target
     * @param greater do we want greater or less than target
     * @param action the action we want performed
     */
    public void addDelay (HwVoltageSensor voltageSensor, double threshold, boolean greater, Runnable action) {
        delays.add(new VoltageDelay(voltageSensor, threshold, greater, action));
    }

    /**
     * @param limitSwitch the limit switch
     * @param wantTrue do we want it to read true or false in order to perform the action
     * @param action the action we want performed
     */
    public void addDelay (HwSwitch limitSwitch, boolean wantTrue, Runnable action) {
        delays.add(new LimitSwitchDelay(limitSwitch, wantTrue, action));
    }

    public void update() {
        for (Delay delay : delays) {
            delay.update();

            if (delay.isCompleted()) {
                removeDelay(delay);
                finishedDelays.add(delay);
            }
        }

        for (OffsetDelay offsetDelay : offsetDelays) {
            if (offsetDelay.getDelay().isCompleted()) {
                finishedDelays.add(offsetDelay.getDelay());
                removeOffsetDelay(offsetDelay);
            } else if (offsetDelay.getOffset().isCompleted()) {
                addDelay(offsetDelay.getDelay());
                removeOffsetDelay(offsetDelay);
            }
        }
    }
}
