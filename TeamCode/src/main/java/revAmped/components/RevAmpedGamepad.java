package revAmped.components;

import com.qualcomm.robotcore.hardware.Gamepad;

public class RevAmpedGamepad {
    //The name was created to avoid ambiguity with SDK's Gamepad class
    public final Button B = new Button();
    public final Button A = new Button();
    public final Button X = new Button();
    public final Button Y = new Button();
    public final Button Left_Bumper = new Button();
    public final Button Right_Bumper = new Button();
    public final Button Start = new Button();
    public final Button Mode = new Button();
    public final Button Back = new Button();
    public final Button DPAD_Left = new Button();
    public final Button DPAD_Up = new Button();
    public final Button DPAD_Down = new Button();
    public final Button DPAD_Right = new Button();
    public final Button Left_Stick_Button = new Button();
    public final Button Right_Stick_Button = new Button();

    private Gamepad gamepad;

    public RevAmpedGamepad(Gamepad gamepad, Gamepad gamepad2) {
        this.gamepad = gamepad;
    }

    public double smoothControls (double value) {
        return 0.5*Math.tan(1.12*value);
    }
}
