/*
package revAmped.components.Delays;

import java.util.ArrayList;
import java.util.Iterator;

import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwSwitch;
import revAmped.components.Hardware.HwVoltageSensor;

public class DelayManager {
    private volatile ArrayList<Delay> delays = new ArrayList<>();
    private volatile ArrayList<OffsetDelay> offsetDelays = new ArrayList<>();
    private volatile ArrayList<Delay> finishedDelays = new ArrayList<>();

    public void addDelay(Delay delay) {
        if(!delays.contains(delay)) {
            delays.add(delay);
        }
    }

    public void addOffsetDelay(OffsetDelay offsetDelay) {
        if (!offsetDelays.contains(offsetDelay)) {
            offsetDelays.add(offsetDelay);
        }
    }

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

    /*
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

    public void update() {
        ArrayList<Delay> delaysToRemove = new ArrayList<>();
        ArrayList<OffsetDelay> offsetDelaysToRemove = new ArrayList<>();

        for (Delay delay : delays) {
            delay.update();
            if (delay.isCompleted()) {
                delaysToRemove.add(delay);  // Mark for removal
                finishedDelays.add(delay);
            }
        }
        delays.removeAll(delaysToRemove);  // Remove after iteration

        /*
        for (OffsetDelay offsetDelay : offsetDelays) {
            if (offsetDelay.getDelay().isCompleted()) {
                finishedDelays.add(offsetDelay.getDelay());
                offsetDelaysToRemove.add(offsetDelay);  // Mark for removal
            } else if (offsetDelay.getOffset().isCompleted()) {
                addDelay(offsetDelay.getDelay());
                offsetDelaysToRemove.add(offsetDelay);  // Mark for removal
            }
        }
        offsetDelays.removeAll(offsetDelaysToRemove);  // Remove after iteration
    }
}
 */

package revAmped.components.Delays;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ConcurrentHashMap;

import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwSwitch;
import revAmped.components.Hardware.HwVoltageSensor;

public class DelayManager {
    // Using ConcurrentHashMaps to avoid concurrent modification issues
    private final ConcurrentHashMap<Delay, Boolean> delays = new ConcurrentHashMap<>();
    private final ConcurrentHashMap<OffsetDelay, Boolean> offsetDelays = new ConcurrentHashMap<>();
    private final List<Delay> finishedDelays = new ArrayList<>();

    /**
     * Add a delay if it's not already present.
     */
    public void addDelay(Delay delay) {
        delays.putIfAbsent(delay, true);
    }

    /**
     * Add an offset delay if it's not already present.
     */
    public void addOffsetDelay(OffsetDelay offsetDelay) {
        offsetDelays.putIfAbsent(offsetDelay, true);
    }

    /**
     * Remove an offset delay.
     */
    public void removeOffsetDelay(OffsetDelay offsetDelay) {
        offsetDelays.remove(offsetDelay);
    }

    /**
     * Finish the operation associated with the offset delay.
     */
    public void finishOffsetDelay(OffsetDelay offsetDelay) {
        offsetDelay.getDelay().run();
    }

    /**
     * Remove a delay from the map.
     */
    public void removeDelay(Delay delay) {
        delays.remove(delay);
    }

    /**
     * Remove the last delay (if any).
     */
    public void removeLastDelay() {
        if (!delays.isEmpty()) {
            Delay lastDelay = (Delay) delays.keySet().toArray()[delays.size() - 1];
            removeDelay(lastDelay);
        }
    }

    /**
     * Finish a delay.
     */
    public void finishDelay(Delay delay) {
        delay.run();
    }

    /**
     * Get the list of currently active delays.
     */
    public synchronized List<Delay> getDelays() {
        return new ArrayList<>(delays.keySet());
    }

    /**
     * Get the list of finished delays.
     */
    public synchronized List<Delay> getFinishedDelays() {
        return finishedDelays;
    }

    /**
     * Get the list of current offset delays.
     */
    public synchronized List<OffsetDelay> getOffsetDelays() {
        return new ArrayList<>(offsetDelays.keySet());
    }

    /**
     * Update the state of all delays and offset delays.
     */
    public void update() {
        // Temporary lists to hold elements to remove after iteration
        List<Delay> delaysToRemove = new ArrayList<>();
        List<OffsetDelay> offsetDelaysToRemove = new ArrayList<>();

        // Update delays and collect the ones to remove
        for (Delay delay : delays.keySet()) {
            delay.update();
            if (delay.isCompleted()) {
                delaysToRemove.add(delay);
                finishedDelays.add(delay);
            }
        }

        // Remove completed delays after iteration
        for (Delay delay : delaysToRemove) {
            delays.remove(delay);
        }

        // Update offset delays and collect the ones to remove
        for (OffsetDelay offsetDelay : offsetDelays.keySet()) {
            if (offsetDelay.getDelay().isCompleted()) {
                finishedDelays.add(offsetDelay.getDelay());
                offsetDelaysToRemove.add(offsetDelay);
            } else if (offsetDelay.getOffset().isCompleted()) {
                addDelay(offsetDelay.getDelay());
                offsetDelaysToRemove.add(offsetDelay);
            }
        }

        // Remove completed offset delays after iteration
        for (OffsetDelay offsetDelay : offsetDelaysToRemove) {
            offsetDelays.remove(offsetDelay);
        }
    }
}