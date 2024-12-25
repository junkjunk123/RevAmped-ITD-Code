package revAmped.components.CommandScheduler.Old;

import java.util.ConcurrentModificationException;

import revAmped.components.Hardware.HwSwitch;

public class LimitSwitchDelay extends DelayOld {
    private final HwSwitch limitSwitch;
    private final boolean wantTrue;

    public LimitSwitchDelay(HwSwitch limitSwitch, boolean wantTrue, Runnable action) {
        super(action, DelayMethod.limitSwitch);
        this.limitSwitch = limitSwitch;
        this.wantTrue = wantTrue;
    }

    public void update() throws ConcurrentModificationException {
        if (limitSwitch.isTouch() == wantTrue && !completed) {
            action.run();
            completed = true;
        }
    }
}
