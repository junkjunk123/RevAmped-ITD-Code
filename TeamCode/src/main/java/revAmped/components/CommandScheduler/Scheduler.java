package revAmped.components.CommandScheduler;

import java.util.ArrayList;
import java.util.List;

public final class Scheduler {
    private static Scheduler instance;
    public DelayManager delays;
    public DelayChainManager delayChains;
    private ArrayList<ArtificialThread<?>> threadPool;

    public Scheduler() {
        delays = new DelayManager();
        delayChains = new DelayChainManager();
        instance = this;
        threadPool = new ArrayList<>();
    }

    public static synchronized Scheduler getInstance() {
        if (instance == null) instance = new Scheduler();
        return instance;
    }

    public void clear() {
        delays.clear();
        delayChains.clear();
    }

    public void update() {
        delays.update();
        delayChains.update();

        for (ArtificialThread<?> thread : threadPool) {
            thread.loop();
        }
    }

    public void add(Delay delay) {
        delays.add(delay);
    }

    public void addOptionalDelay(boolean runInstantly, Delay delay) {
        delays.addOptionalDelay(runInstantly, delay);
    }

    public void run(String identifier) {
        delayChains.run(identifier);
    }

    public boolean whenFinished(String identifier, Runnable onComplete) {
        boolean finished = delayChains.isFinished(identifier);

        if (finished && onComplete != null) {
           onComplete.run();
        }

        return finished;
    }

    public void start(ArtificialThread<?> thread) {
        thread.start();
        threadPool.add(thread);
    }

    public boolean isFinished(String identifier) {
        return delayChains.isFinished(identifier);
    }
}
