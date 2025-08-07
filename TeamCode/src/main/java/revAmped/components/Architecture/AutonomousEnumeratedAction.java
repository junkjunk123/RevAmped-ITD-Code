package revAmped.components.Architecture;

import com.pedropathing.follower.Follower;

import java.util.function.BooleanSupplier;
import static revAmped.components.Architecture.AutonomousActionExecutor.driving;
import static revAmped.components.Architecture.AutonomousActionExecutor.preloadDriveTimer;

import revAmped.components.CommandScheduler.RunnableTask;

/**
 * AutonomousEnumeratedAction is an abstract class that defines the structure for autonomous actions
 * in a robot's autonomous mode. It provides methods for initialization, looping through the action,
 * checking if the action is finished driving, and generating the next state.
 */
public abstract class AutonomousEnumeratedAction {
    protected boolean completed = false;
    protected boolean initCompleted = false;
    protected abstract void init();
    protected abstract void loop();
    public abstract boolean isFinishedDriving();

    /**
     * Checks if the action has finished driving.
     * @return true if the action is finished driving or the preload drive timer has exceeded the specified milliseconds to drive,
     */
    public boolean finishedDriving() {
        boolean result = (isFinishedDriving() || preloadDriveTimer.milliseconds() > millisToDrive()) && driving;
        if (result) driving = false;
        return result;
    }

    /**
     * Returns a unique identifier for the action.
     * @return an empty string by default, can be overridden to provide a specific identifier
     */
    public String identifier() {return "";}

    /**
     * Returns a NextStateGenerator that generates the next state of the action.
     * @return a default implementation that increments the current state by 1
     */
    public NextStateGenerator nextStateGenerator() {return i -> i+1;}

    /**
     * Updates the action by initializing it if not already completed, and looping through it if it is not completed.
     * @return true if the action is completed, false otherwise
     */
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

    /**
     * NextStateGenerator is an interface that defines a method to generate the next state of an action.
     */
    public interface NextStateGenerator {
        int nextState(int current);
    }

    /**
     * Creates a BooleanSupplier that checks if the Follower is busy.
     * @param follower the Follower instance to check
     * @return a BooleanSupplier that returns true if the Follower is not busy, false otherwise
     */
    public static BooleanSupplier followerBusy(Follower follower) {
        return () -> !follower.isBusy();
    }

    /**
     * Returns the number of milliseconds to drive for this action.
     * By default, it returns -1, indicating no specific time limit.
     * Subclasses can override this method to specify a different duration.
     * @return the number of milliseconds to drive, or -1 if not specified
     */
    public double millisToDrive() {
        return -1;
    }

    /**
     * Resets the action to its initial state.
     * This method sets the completed flag to false and the initCompleted flag to false.
     */
    public boolean isCompleted() {
        return completed;
    }
}
