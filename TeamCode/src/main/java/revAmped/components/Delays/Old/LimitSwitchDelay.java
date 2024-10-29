package revAmped.components.Delays.Old;

import java.util.ConcurrentModificationException;

import revAmped.components.Hardware.HwSwitch;

public class LimitSwitchDelay extends DelayOld {
    private final HwSwitch limitSwitch;
    private final boolean wantTrue;
    private final boolean continueRunning;

    public LimitSwitchDelay(HwSwitch limitSwitch, boolean wantTrue, Runnable action, boolean continueRunning) {
        super(action, DelayMethod.limitSwitch);
        this.limitSwitch = limitSwitch;
        this.wantTrue = wantTrue;
        this.continueRunning = continueRunning;
        limitSwitch.setRunning(true);
    }

    public LimitSwitchDelay(HwSwitch limitSwitch, boolean wantTrue, Runnable action) {
        this(limitSwitch, wantTrue, action, false);
    }

    public void update() throws ConcurrentModificationException {
        if (limitSwitch.isTouching() == wantTrue && !completed) {
            action.run();
            completed = true;
            limitSwitch.setRunning(continueRunning);
        }
    }
}
