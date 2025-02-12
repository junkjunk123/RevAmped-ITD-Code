package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;

@TeleOp(name = "SensorBrushlandColorAnalog", group = "Test")
public class AnalogBrunchlandColorSensorTest extends OpMode {
    private AnalogInput pin0;

    @Override
    public void init() {
        pin0 = hardwareMap.get(AnalogInput.class, "pin0");
    }

    @Override
    public void loop() {
        telemetry.addData("Hue", pin0.getVoltage() / 3.3 * 360);
        telemetry.update();
    }
}
