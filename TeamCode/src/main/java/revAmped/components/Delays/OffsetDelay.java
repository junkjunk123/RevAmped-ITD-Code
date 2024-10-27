package revAmped.components.Delays;

public class OffsetDelay {
    private final Delay delay;
    private final Delay offset;

    public OffsetDelay(Delay delay, Delay offset) {
        this.delay = delay;
        this.offset = offset;
    }

    public Delay getDelay() {
        return delay;
    }

    public Delay getOffset() {
        return offset;
    }
}
