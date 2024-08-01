package revAmped.components;

import com.qualcomm.robotcore.hardware.Gamepad;

public class Gamepads {

    public static void updateGamepads (Gamepad gamepadPrevious1, Gamepad gamepadPrevious2, Gamepad gamepad1, Gamepad gamepad2) {
        gamepadPrevious1.copy(gamepad1);
        gamepadPrevious2.copy(gamepad2);
    }

    public static boolean risingEdge (boolean previous, boolean current) {
        if (current && !previous) {
            return true;
        } else {
            return false;
        }
    }

    public static boolean fallingEdge (boolean previous, boolean current) {
        if (!current && previous) {
            return true;
        } else {
            return false;
        }
    }
}
