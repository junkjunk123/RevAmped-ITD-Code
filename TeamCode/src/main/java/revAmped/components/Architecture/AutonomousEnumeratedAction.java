package revAmped.components.Architecture;

import com.pedropathing.follower.Follower;

import java.util.function.BooleanSupplier;
import static revAmped.components.Architecture.AutonomousActionExecutor.driving;
import static revAmped.components.Architecture.AutonomousActionExecutor.preloadDriveTimer;

import revAmped.components.CommandScheduler.RunnableTask;

public abstract class AutonomousEnumeratedAction implements RunnableTask {
    protected boolean completed = false;
    protected boolean initCompleted = false;
    protected abstract void init();
    protected abstract void loop();
    public abstract boolean isFinishedDriving();

    public boolean finishedDriving() {
        boolean result = (isFinishedDriving() || preloadDriveTimer.milliseconds() > millisToDrive()) && driving;
        if (result) driving = false;
        return result;
    }

    public String identifier() {return "";}
    public NextStateGenerator nextStateGenerator() {return i -> i+1;}

    public boolean update() {
        if (!initCompleted) {
            if (millisToDrive() > 0) AutonomousActionExecutor.preloadDriveTimer.reset();
            init();
            initCompleted = true;
        } else if (!completed) {
            loop();
        }

        return completed;
    }

    public interface NextStateGenerator {
        int nextState(int current);
    }

    public static BooleanSupplier followerBusy(Follower follower) {
        return () -> !follower.isBusy();
    }

    public void reset() {}

    public double millisToDrive() {
        return -1;
    }

    @Override
    public boolean isCompleted() {
        return completed;
    }
}
