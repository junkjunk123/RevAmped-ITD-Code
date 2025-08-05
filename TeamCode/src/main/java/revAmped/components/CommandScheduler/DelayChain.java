package revAmped.components.CommandScheduler;
import java.util.List;

public class DelayChain implements RunnableTask {
    private final List<RunnableTask> delays;
    private int currentIndex = 0;
    private boolean completed = false;
    private boolean active = false;

    public DelayChain(String identifier, RunnableTask... delays) {
        this.delays = List.of(delays);
        Scheduler.getInstance().delayChains.add(this, identifier);
    }

    public DelayChain(RunnableTask... delays) {
        this.delays = List.of(delays);
    }

    public void reset() {
        completed = false;
        currentIndex = 0;
        delays.forEach(RunnableTask::reset);
    }

    public boolean update() {
        if (completed || delays.isEmpty()) return true;
        RunnableTask current = delays.get(currentIndex);
        current.update();

        if (current.isCompleted()) {
            currentIndex++;
            if (currentIndex >= delays.size()) {
                completed = true;
            }
        }

        return isCompleted();
    }

    public boolean isCompleted() {
        return completed;
    }

    private void activate() {
        active = true;
    }

    public boolean isActive() {
        return active;
    }

    public int getCurrentIndex() {
        return currentIndex;
    }

    public void run() {
        reset();
        activate();
    }

    public boolean currentIndexComplete() {
        if (currentIndex >= delays.size()) return true;
        return delays.get(currentIndex).isCompleted();
    }
}
