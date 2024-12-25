package revAmped.components.CommandScheduler.Old;

public class OffsetDelay {
    private final DelayOld delay;
    private final DelayOld offset;

    public OffsetDelay(DelayOld delay, DelayOld offset) {
        this.delay = delay;
        this.offset = offset;
    }

    public DelayOld getDelay() {
        return delay;
    }

    public DelayOld getOffset() {
        return offset;
    }
}
