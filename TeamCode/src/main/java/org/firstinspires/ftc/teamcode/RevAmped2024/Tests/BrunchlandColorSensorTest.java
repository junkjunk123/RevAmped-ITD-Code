package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDColorSensor;

public class BrunchlandColorSensorTest extends OpMode {
    private DigitalChannel pin0;
    private DigitalChannel pin1;

    @Override
    public void init() {
        pin0 = hardwareMap.get(DigitalChannel.class, "pin0");
        pin1 = hardwareMap.get(DigitalChannel.class, "pin1");
    }

    @Override
    public void loop() {
        ITDColorSensor.DetectionColor color = ITDColorSensor.DetectionColor.None;

        if (pin1.getState() && pin0.getState()) {
            color = ITDColorSensor.DetectionColor.Yellow;
        } else if (pin1.getState() && !pin0.getState()) {
            color = ITDColorSensor.DetectionColor.Red;
        } else if (!pin1.getState() && pin0.getState()) {
            color = ITDColorSensor.DetectionColor.Blue;
        }

        telemetry.addData("color",color.name());
        telemetry.update();
    }
}
