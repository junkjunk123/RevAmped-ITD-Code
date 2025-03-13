package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes;

import com.qualcomm.hardware.lynx.LynxI2cDeviceSynch;

public class ITDDualRevColorSensor {
    public final ITDColorSensor leftColorSensor;
    public final ITDColorSensor rightColorSensor;
    private ITDColorSensor.DetectionColor color = ITDColorSensor.DetectionColor.None;

    public ITDDualRevColorSensor(ITDColorSensor leftColorSensor, ITDColorSensor rightColorSensor) {
        this.leftColorSensor = leftColorSensor;
        this.rightColorSensor = rightColorSensor;
        ((LynxI2cDeviceSynch) leftColorSensor.getColorSensor().getDeviceClient()).setBusSpeed(LynxI2cDeviceSynch.BusSpeed.FAST_400K);
        ((LynxI2cDeviceSynch) rightColorSensor.getColorSensor().getDeviceClient()).setBusSpeed(LynxI2cDeviceSynch.BusSpeed.FAST_400K);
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
        ITDColorSensor.DetectionColor leftColor = leftColorSensor.getColor(11);
        ITDColorSensor.DetectionColor rightColor = rightColorSensor.getColor(-11);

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
