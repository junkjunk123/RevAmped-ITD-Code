package revAmped.components.PedroEnhancements;

import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;

public abstract class AutonomousActionExecutor {
    public static final ElapsedTime overallTimer = new ElapsedTime();
    public static final ElapsedTime preloadDriveTimer = new ElapsedTime();
    protected List<AutonomousEnumeratedAction> actions;
    private static int autoState = 0;
    public static boolean driving = false;

    public AutonomousActionExecutor() {
        buildActions();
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
