package revAmped.components.CommandScheduler;

import revAmped.components.Architecture.AutonomousActionExecutor;

public abstract class AutonomousCommandAction implements RunnableTask {
    protected boolean completed = false;
    protected boolean initCompleted = false;
    protected abstract void init();
    protected abstract void loop();

    public boolean update() {
        if (!initCompleted) {
            init();
            initCompleted = true;
        } else if (!completed) {
            loop();
        }

        return completed;
    }

    @Override
    public boolean isCompleted() {
        return completed;
    }

    @Override
    public void reset() {
        //lol
    }
}
