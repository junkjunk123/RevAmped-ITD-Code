package revAmped.components.Delays;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Collections;
import java.util.HashSet;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.function.BooleanSupplier;
import java.util.stream.Collectors;

public class DelayManager2 {
    private final Set<Delay2> delays = ConcurrentHashMap.newKeySet();

    public DelayManager2(){}

    /**
     * Adds a Delay2 object to the set.
     */
    public void add(Delay2 delay) {
        delays.add(delay);
    }

    /**
     * Removes a Delay2 object from the set.
     */
    public void remove(Delay2 delay) {
        delays.remove(delay);
    }

    /**
     * Returns a safe, unmodifiable copy of the current set of delays.
     * Useful for asynchronous access without risk of ConcurrentModificationException.
     */
    public Set<Delay2> getDelays() {
        // Return an unmodifiable copy of the set to ensure thread safety
        return Set.copyOf(delays);
    }

    public void clear() {
        delays.clear();
    }

    /**
     * Updates all Delay2 objects in the set. 
     * If a Delay2 is completed, it is removed from the set.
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