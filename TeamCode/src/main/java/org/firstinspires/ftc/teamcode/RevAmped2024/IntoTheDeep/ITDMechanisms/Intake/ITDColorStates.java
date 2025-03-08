package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

public class ITDColorStates {
    private final ITDBrushlandColorSensor colorSensor; //LEFT
    private final ITDBrushlandColorSensor secondaryColorSensor; //RIGHT
    private ITDColorSensor.DetectionColor color = ITDColorSensor.DetectionColor.None;

    public ITDColorStates(ITDBrushlandColorSensor colorSensor, ITDBrushlandColorSensor secondaryColorSensor) {
        this.colorSensor = colorSensor;
        this.secondaryColorSensor = secondaryColorSensor;
    }

    public void update() {
        color = null;
        colorSensor.update();
        secondaryColorSensor.update();
    }

    public ITDColorSensor.DetectionColor getColor() {
        if (color == null) {
            updateColor();
        }

        return color;
    }

    public String detectionColorToString() {
        return getColor().name();
    }

    public ITDBrushlandColorSensor getColorSensor() {
        return colorSensor;
    }

    public ITDBrushlandColorSensor getSecondaryColorSensor() {
        return secondaryColorSensor;
    }

    public void updateColor() {
        ITDColorSensor.DetectionColor primaryColor = colorSensor.getColor();

        if (primaryColor != ITDColorSensor.DetectionColor.Yellow) {
            color = primaryColor;
        } else {
            ITDColorSensor.DetectionColor secondaryColor = secondaryColorSensor.getColor();

            if (secondaryColor != ITDColorSensor.DetectionColor.Red) {
                color = secondaryColor;
            } else {
                color = primaryColor;;
            }
        }
    }
}
