package revAmped.components.PedroEnhancements;

import com.pedropathing.pathgen.PathChain;

public abstract class AutonomousEnumeratedAction {
    protected boolean completed = false;
    protected boolean initCompleted = false;

    protected abstract void init();
    protected abstract void loop();
    public abstract boolean finishedDriving();

    public boolean update() {
        if (!initCompleted) {
            init();
            initCompleted = true;
        }

        if (!completed) {
            loop();
        }

        return completed;
    }
}
