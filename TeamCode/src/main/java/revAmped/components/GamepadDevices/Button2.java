package revAmped.components.GamepadDevices;

/**
 * Button2 class is a simple button handler that can be used to track the state of a button.
 * It provides methods to check if the button is pressed, released, or toggled.
 * The button state is updated with the `update` method.
 */
public class Button2 {
    private boolean button;
    private boolean lastButton = false;
    private boolean isToggled = false;

    /**
     * Constructor to initialize the button state.
     *
     * @param button initial state of the button
     */
    public Button2(boolean button) {
        this.button = button;
    }

    /**
     * Updates the button state.
     *
     * @param currentButton the current state of the button
     */
    public void update(boolean currentButton) {
        lastButton = button;
        button = currentButton;
    }

    /**
     * @return raw button value without filters
     */
    public boolean isTrue() {
        return button;
    }

    /**
     * @return Button press with rising edge trigger
     */
    public boolean isPress() {
        boolean isPress = button && !lastButton;
        if (isPress) {
            isToggled = !isToggled;
        }
        return isPress;
    }

    /**
     * @return Button press with falling edge trigger
     */
    public boolean isPressFalling() {
        boolean isPress = isReleased();
        if (isPress) {
            isToggled = !isToggled;
        }
        return isPress;
    }

    /**
     * @return if its toggled on, starts toggled off
     */
    public boolean isToggled() {
        isPress();
        return isToggled;
    }

    /**
     * @return returns if its just released
     */
    private boolean isReleased() {
        return !button && lastButton;
    }
}
