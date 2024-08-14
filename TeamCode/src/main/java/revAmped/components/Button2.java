package revAmped.components;

public class Button2 {
    private volatile boolean button;
    private volatile boolean lastButton = false;
    private boolean isToggled = false;

    public Button2(boolean button) {
        this.button = button;
    }

    public void update(boolean currentButton) {
        lastButton = button;
        button = currentButton;
    }

    public boolean isTrue() {
        return button;
    }

    public boolean isPress() {
        boolean isPress = button && !lastButton;
        if (isPress) {
            isToggled = !isToggled;
        }
        return isPress;
    }

    public boolean isToggled() {
        isPress();
        return isToggled;
    }

    public boolean isReleased() {
        return !button && lastButton;
    }
}
