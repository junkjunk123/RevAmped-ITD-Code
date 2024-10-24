package revAmped.components.Delays;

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

    public ArrayList<Delay> getDelays() {
        return delays;
    }

    public ArrayList<Delay> getFinishedDelays() {
        return finishedDelays;
    }

    public ArrayList<OffsetDelay> getOffsetDelays() {
        return offsetDelays;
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
