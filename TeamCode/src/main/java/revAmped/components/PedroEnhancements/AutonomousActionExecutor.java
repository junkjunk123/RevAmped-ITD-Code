package revAmped.components.PedroEnhancements;

import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;

public abstract class AutonomousActionExecutor {
    public static ElapsedTime overallTimer;
    public static ElapsedTime preloadDriveTimer;
    protected List<AutonomousEnumeratedAction> actions;
    private static int autoState;
    public static boolean driving;

    public AutonomousActionExecutor() {
        overallTimer = new ElapsedTime();
        preloadDriveTimer = new ElapsedTime();
        actions = List.of();
        autoState = 0;
        driving = false;
    }

    public void setAutoState(int state) {
        autoState = state;
        driving = true;
    }

    public abstract void buildActions();

    public AutonomousEnumeratedAction getAutoStateAction(int autoState) {
        return actions.get(autoState);
    }

    public boolean update() {
        return actions.get(autoState).update();
    }

    public static int getAutoState() {
        return autoState;
    }
}
