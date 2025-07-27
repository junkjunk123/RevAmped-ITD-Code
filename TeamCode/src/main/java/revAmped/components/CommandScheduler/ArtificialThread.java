package revAmped.components.CommandScheduler;

import java.util.function.BooleanSupplier;

public abstract class ArtificialThread<T> {
    private boolean isRunning = false;
    private boolean init = false;
    private boolean terminated = false;
    public T result;

    public void start() {
        isRunning = true;
    }

    public void run() {
        if (terminated) {
            return; // Do not run if terminated
        }

        if (!init) {
            init();
            init = true;
        }

        if (!isRunning) {
            evaluate();
        }

        if (!isRunning) {
            loop();
        }
    }

    public abstract void loop();
    public abstract void init();
    public abstract void evaluate();

    public boolean isRunning() {
        return isRunning;
    }

    public void stop() {
        isRunning = false;
    }

    public void sleep(double millis) {
        isRunning = false;
        Scheduler.getInstance().add(new Delay(millis, () -> isRunning = true));
    }

    public void sleepUntil(BooleanSupplier condition) {
        isRunning = false;
        Scheduler.getInstance().add(new Delay(condition, () -> isRunning = true));
    }

    public void sleepUntil(DelayedResult<T> condition) {
        isRunning = false;
        Scheduler.getInstance().add(new Delay(condition::isDone, () -> isRunning = true));
    }

    public T terminateAndGetResult() {
        isRunning = false;
        terminated = true;
        return result;
    }

    public boolean isTerminated() {
        return terminated;
    }

    public void terminate() {
        isRunning = false;
        terminated = true;
        result = null; // Clear result on termination
    }

    public T getResultNow() {
        return result;
    }

    public DelayedResult<T> getResult() {
        return new DelayedResult<>(() -> result);
    }
}
