package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes;

public class ITDColorStates {
    private final ITDBrushlandColorSensor primaryColorSensor; //LEFT
    private final ITDBrushlandColorSensor secondaryColorSensor; //RIGHT
    private ITDColorSensor.DetectionColor color = ITDColorSensor.DetectionColor.None;

    public ITDColorStates(ITDBrushlandColorSensor primaryColorSensor, ITDBrushlandColorSensor secondaryColorSensor) {
        this.primaryColorSensor = primaryColorSensor;
        this.secondaryColorSensor = secondaryColorSensor;
    }

    public void update() {
        color = null;
        primaryColorSensor.update();
        secondaryColorSensor.update();
    }

    public ITDColorSensor.DetectionColor getColor() {
        if (color == null) {
            color = updateColor();
        }

        return color;
    }

    public String detectionColorToString() {
        return getColor().name();
    }

    public ITDBrushlandColorSensor getPrimaryColorSensor() {
        return primaryColorSensor;
    }

    public ITDBrushlandColorSensor getSecondaryColorSensor() {
        return secondaryColorSensor;
    }

    public ITDColorSensor.DetectionColor updateColor() {
        ITDColorSensor.DetectionColor primaryColor = primaryColorSensor.getColor();
        ITDColorSensor.DetectionColor secondaryColor = secondaryColorSensor.getColor();

        if (primaryColor == ITDColorSensor.DetectionColor.Red || secondaryColor == ITDColorSensor.DetectionColor.Red) {
            return ITDColorSensor.DetectionColor.Red;
        }

        if (primaryColor == ITDColorSensor.DetectionColor.Blue || secondaryColor == ITDColorSensor.DetectionColor.Blue) {
            return ITDColorSensor.DetectionColor.Blue;
        }

        if (primaryColor == ITDColorSensor.DetectionColor.Yellow) {
            if (secondaryColor == ITDColorSensor.DetectionColor.Yellow) {
                return ITDColorSensor.DetectionColor.Yellow;
            } else if (secondaryColor == ITDColorSensor.DetectionColor.None) {
                return ITDColorSensor.DetectionColor.Red;
            }
        }

        if (secondaryColor == ITDColorSensor.DetectionColor.Yellow) {
            return ITDColorSensor.DetectionColor.Yellow;
        }

        return ITDColorSensor.DetectionColor.None;
    }
}
