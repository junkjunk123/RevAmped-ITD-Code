package revAmped.components.CommandScheduler;

import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;

public class ActionManager {
    private final ConcurrentHashMap<String, Action> actions = new ConcurrentHashMap<>();

    public ActionManager() {}

    public void run(String identifier, Runnable action, int count) {
        actions.compute(identifier, (key, existingAction) -> {
            if (existingAction == null || existingAction.isCompleted()) {
                Action newAction = new Action(identifier, action, count);
                newAction.run();
                return newAction;
            } else {
                existingAction.run();
                return existingAction;
            }
        });
    }

    public void remove(String identifier) {
        actions.remove(identifier);
    }

    public void clear() {
        actions.clear();
    }

    public Set<Action> getActions() {
        return Set.copyOf(actions.values());
    }

    public Set<String> getIdentifiers() {
        return Set.copyOf(actions.keySet());
    }
}