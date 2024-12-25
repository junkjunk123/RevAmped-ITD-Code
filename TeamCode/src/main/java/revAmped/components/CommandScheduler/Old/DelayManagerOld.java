package revAmped.components.CommandScheduler.Old;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import java.util.concurrent.CopyOnWriteArrayList;

public class DelayManagerOld {
    private final CopyOnWriteArrayList<DelayOld> delays = new CopyOnWriteArrayList<>();
    private final CopyOnWriteArrayList<OffsetDelay> offsetDelays = new CopyOnWriteArrayList<>();
    private final CopyOnWriteArrayList<DelayOld> finishedDelays = new CopyOnWriteArrayList<>();
    private LinearOpMode op;

    public DelayManagerOld(){}

    public DelayManagerOld(LinearOpMode op) {
        this.op = op;
    }

    public void addDelay(DelayOld delay) {
        // Only synchronize the check and add to prevent duplicates
        synchronized (delays) {
            if (!delays.contains(delay)) {
                delays.add(delay);
            }
        }
    }

    public void addOffsetDelay(OffsetDelay offsetDelay) {
        synchronized (offsetDelays) {
            if (!offsetDelays.contains(offsetDelay)) {
                offsetDelays.add(offsetDelay);
            }
        }
    }

    public void removeDelay(DelayOld delay) {
        synchronized (delays) {
            delays.remove(delay);
        }
    }

    public void removeOffsetDelay(OffsetDelay offsetDelay) {
        synchronized (offsetDelays) {
            offsetDelays.remove(offsetDelay);
        }
    }

    public void finishDelay(DelayOld delay) {
        delay.run();
    }

    public void update() {
        if (op == null || op.opModeIsActive()) {
            // Use local copies to avoid concurrent modification issues
            CopyOnWriteArrayList<DelayOld> currentDelays = new CopyOnWriteArrayList<>(delays);
            CopyOnWriteArrayList<OffsetDelay> currentOffsetDelays = new CopyOnWriteArrayList<>(offsetDelays);

            for (DelayOld delay : currentDelays) {
                delay.update();
                if (delay.isCompleted()) {
                    finishedDelays.add(delay);
                    removeDelay(delay); // This can still safely be called since we're using a local copy
                }
            }

            for (OffsetDelay offsetDelay : currentOffsetDelays) {
                if (offsetDelay.getDelay().isCompleted()) {
                    finishedDelays.add(offsetDelay.getDelay());
                    removeOffsetDelay(offsetDelay); // Same here
                } else if (offsetDelay.getOffset().isCompleted()) {
                    addDelay(offsetDelay.getDelay());
                    removeOffsetDelay(offsetDelay);
                }
            }
        }
    }

    public CopyOnWriteArrayList<DelayOld> getDelays() {
        return new CopyOnWriteArrayList<>(delays); // Return a copy for safety
    }

    public CopyOnWriteArrayList<DelayOld> getFinishedDelays() {
        return new CopyOnWriteArrayList<>(finishedDelays); // Return a copy for safety
    }

    public CopyOnWriteArrayList<OffsetDelay> getOffsetDelays() {
        return new CopyOnWriteArrayList<>(offsetDelays); // Return a copy for safety
    }

    public void clear() {
        delays.clear();
    }
}