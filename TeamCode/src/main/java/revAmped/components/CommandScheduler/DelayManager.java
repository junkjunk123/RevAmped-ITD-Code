package revAmped.components.CommandScheduler;

import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.function.BooleanSupplier;

public class DelayManager {
    private final Set<Delay> delays = ConcurrentHashMap.newKeySet();
    private final Set<CancelableDelay> cancelableDelays = ConcurrentHashMap.newKeySet();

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

    public void addCancelableDelay(CancelableDelay cancelableDelay) {
        cancelableDelays.add(cancelableDelay);
    }

    /**
     * Removes a Delay object from the set.
     */
    public void remove(Delay delay) {
        delays.remove(delay);
    }

    /**
     * Removes a Delay object from the set.
     */
    public void remove(CancelableDelay delay) {
        cancelableDelays.remove(delay);
    }

    /**
     * Returns a safe, unmodifiable copy of the current set of delays.
     * Useful for asynchronous access without risk of ConcurrentModificationException.
     */
    public Set<Delay> getDelays() {
        // Return an unmodifiable copy of the set to ensure thread safety
        return Set.copyOf(delays);
    }

    public Set<CancelableDelay> getCancelableDelays() {
        return Set.copyOf(cancelableDelays);
    }

    public void clear() {
        delays.clear();
        cancelableDelays.clear();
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

        cancelableDelays.forEach(delay -> {
            delay.update();
            if (delay.isCompleted()) {
                cancelableDelays.remove(delay);
            }
        });
    }
}