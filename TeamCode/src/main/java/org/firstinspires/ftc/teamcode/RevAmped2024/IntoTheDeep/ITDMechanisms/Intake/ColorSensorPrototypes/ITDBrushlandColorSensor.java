package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes;

import revAmped.components.Hardware.HwDevice;
import revAmped.components.Hardware.HwSwitch;

public class ITDBrushlandColorSensor implements HwDevice {
    private final HwSwitch pin0;
    private final HwSwitch pin1;
    private ITDColorSensor.DetectionColor color = ITDColorSensor.DetectionColor.None;

    public ITDBrushlandColorSensor(HwSwitch pin0, HwSwitch pin1) {
        this.pin0 = pin0;
        this.pin1 = pin1;
    }


    @Override
    public String getId() {
        return pin0.getId() + pin1.getId();
    }

    @Override
    public void update() {
        pin0.update();
        pin1.update();
        color = null;
    }

    public ITDColorSensor.DetectionColor getColor() {
        if (color == null) {
            updateColor();
        }

        return color;
    }

    private void updateColor() {
        if (pin1.isTouch() && pin0.isTouch()) {
            color = ITDColorSensor.DetectionColor.Yellow;
        } else if (pin1.isTouch() && !pin0.isTouch()) {
            color = ITDColorSensor.DetectionColor.Red;
        } else if (!pin1.isTouch() && pin0.isTouch()) {
            color = ITDColorSensor.DetectionColor.Blue;
        } else {
            color = ITDColorSensor.DetectionColor.None;
        }
    }

    public String detectionColorToString() {
        return getColor().name();
    }

    public boolean getPin0State() {
        return pin0.isTouch();
    }

    public boolean getPin1State() {
        return pin1.isTouch();
    }
}
