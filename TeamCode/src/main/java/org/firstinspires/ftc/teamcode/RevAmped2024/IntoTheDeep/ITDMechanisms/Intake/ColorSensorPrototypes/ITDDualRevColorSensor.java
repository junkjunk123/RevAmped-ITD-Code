package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes;

public class ITDDualRevColorSensor {
    public final ITDColorSensor leftColorSensor;
    public final ITDColorSensor rightColorSensor;
    private ITDColorSensor.DetectionColor color = ITDColorSensor.DetectionColor.None;

    public ITDDualRevColorSensor(ITDColorSensor leftColorSensor, ITDColorSensor rightColorSensor) {
        this.leftColorSensor = leftColorSensor;
        this.rightColorSensor = rightColorSensor;
    }

    public void update() {
        color = null;
        leftColorSensor.update();
        rightColorSensor.update();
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

    public ITDColorSensor.DetectionColor updateColor() {
        ITDColorSensor.DetectionColor leftColor = leftColorSensor.getColor();
        ITDColorSensor.DetectionColor rightColor = rightColorSensor.getColor();

        if (leftColor == ITDColorSensor.DetectionColor.Red || rightColor == ITDColorSensor.DetectionColor.Red) {
            return ITDColorSensor.DetectionColor.Red;
        }

        if (leftColor == ITDColorSensor.DetectionColor.Blue || rightColor == ITDColorSensor.DetectionColor.Blue) {
            return ITDColorSensor.DetectionColor.Blue;
        }

        if (leftColor == ITDColorSensor.DetectionColor.Yellow && rightColor == ITDColorSensor.DetectionColor.Yellow) {
            return ITDColorSensor.DetectionColor.Yellow;
        }

        return ITDColorSensor.DetectionColor.None;
    }
}
