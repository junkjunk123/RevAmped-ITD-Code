package revAmped.components.CommandScheduler;

import java.util.Collections;
import java.util.Comparator;
import java.util.IdentityHashMap;
import java.util.Iterator;
import java.util.Objects;
import java.util.concurrent.ConcurrentSkipListSet;
import java.util.Set;
import java.util.function.BooleanSupplier;

public class DelayManager {
    private final Set<Delay> delays = Collections.newSetFromMap(new IdentityHashMap<>());

    public DelayManager() {}

    /**
     * Adds a Delay object to the set.
     */
    public void add(Delay delay) {
        delays.add(delay);
    }

    /**
     * @param millis time for delay
     * @param action action to be performed
     */
    public void add(double millis, Runnable action) {
        add(new Delay(millis, action));
    }

    /**
     * Sets the action to occur a set amount of time after the condition is satisfied
     */
    public void add(double millis, BooleanSupplier condition, Runnable action) {
        add(new Delay(condition, () -> add(new Delay(millis, action))));
    }

    public void addOptionalDelay(boolean runInstantly, Delay delay) {
        if (runInstantly) {
            delay.run();
        } else {
            add(delay);
        }
    }

    public void addOptionalDelay(boolean runInstantly, double millis, Runnable action) {
        if (runInstantly) {
            action.run();
        } else {
            add(millis, action);
        }
    }

    public void addMinTimeToRunDelay(double minTime, BooleanSupplier condition, Runnable action) {
        add(new Delay(minTime, () -> add(new Delay(condition, action))));
    }

    /**
     * Removes a Delay object from the set.
     */
    public void remove(Delay delay) {
        delays.remove(delay);
    }

    /**
     * Returns a safe, unmodifiable copy of the current set of delays.
     * Useful for asynchronous access without risk of ConcurrentModificationException.
     */
    public Set<Delay> getDelays() {
        return Set.copyOf(delays);  // Returns a snapshot of the set for safety
    }

    public void clear() {
        delays.clear();
    }

    /**
     * Updates all Delay objects in the set.
     * If a Delay is completed, it is removed from the set.
     */
    public void update() {
        // Iterate through the set and check for completed delays
        Iterator<Delay> it = delays.iterator();
        while (it.hasNext()) {
            Delay task = it.next();
            task.update();
            if (task.isCompleted()) {
                it.remove();  // Safe removal during iteration
            }
        }
    }
}