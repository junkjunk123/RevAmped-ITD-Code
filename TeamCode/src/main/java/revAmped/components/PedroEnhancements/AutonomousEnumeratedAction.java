package revAmped.components.PedroEnhancements;

public abstract class AutonomousEnumeratedAction {
    protected boolean completed = false;
    protected boolean initCompleted = false;
    protected abstract void init();
    protected abstract void loop();
    public abstract boolean finishedDriving();
    public String identifier() {return "";}

    public boolean update() {
        if (!initCompleted) {
            init();
            initCompleted = true;
        } else if (!completed) {
            loop();
        }

        return completed;
    }
}
