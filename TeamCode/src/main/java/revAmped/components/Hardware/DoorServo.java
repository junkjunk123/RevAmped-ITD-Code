package revAmped.components.Hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;

public class DoorServo extends HwServo {
    private boolean isOpen;
    private boolean holdOpen = false;

    private float OPEN_POSITION;
    private float CLOSE_POSITION;

    public DoorServo(HardwareMap hardwareMap, String id, float INITIAL_POSITION, float OPEN_POSITION, float CLOSE_POSITION) throws IllegalArgumentException {
        super(hardwareMap, id, OPEN_POSITION);

        if (INITIAL_POSITION == OPEN_POSITION) {
            isOpen = true;
        } else if (INITIAL_POSITION == CLOSE_POSITION) {
            isOpen = false;
        }

        this.OPEN_POSITION = OPEN_POSITION;
        this.CLOSE_POSITION = CLOSE_POSITION;
    }

    public void open() {
        setPositionFaster(OPEN_POSITION);
        isOpen = true;
    }

    public void close() {
        setPositionFaster(CLOSE_POSITION);
        isOpen = false;
    }

    public float getPosition() {
        if (isOpen) {
            return OPEN_POSITION;
        } else {
            return CLOSE_POSITION;
        }
    }

    public void holdOpen() {
        holdOpen = true;
        isOpen = true;
    }

    public void holdClose() {
        holdOpen = false;
        isOpen = false;
    }

    public void update() {
        if (holdOpen) {
            setPositionFaster(OPEN_POSITION);
        } else {
            setPositionFaster(CLOSE_POSITION);
        }
    }

    public boolean isOpen() {
        return isOpen;
    }
}