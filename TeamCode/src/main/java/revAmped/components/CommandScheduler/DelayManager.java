package revAmped.components.CommandScheduler;

import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.function.BooleanSupplier;

public class DelayManager {
    private final Set<Delay> delays = ConcurrentHashMap.newKeySet();

    public DelayManager(){}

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
        // Return an unmodifiable copy of the set to ensure thread safety
        return Set.copyOf(delays);
    }

    public void clear() {
        delays.clear();
    }

    /**
     * Updates all Delay objects in the set.
     * If a Delay is completed, it is removed from the set.
     */
    public void update() {
        delays.forEach(delay -> {
            delay.update();
            if (delay.isCompleted()) {
                delays.remove(delay);
            }
        });
    }
}