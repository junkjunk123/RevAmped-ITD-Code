package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDBrushlandColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColorStates;

import revAmped.components.Hardware.HwSwitch;

//@Disabled
@TeleOp(name = "SensorBrushlandColor", group = "Test")
public class BrunchlandColorSensorTest extends OpMode {
    private ITDBrushlandColorSensor colorSensor;

    @Override
    public void init() {
        HwSwitch pin0 = new HwSwitch(hardwareMap, "pin0",true, false);
        HwSwitch pin1 = new HwSwitch(hardwareMap, "pin1",true,false);
        colorSensor = new ITDBrushlandColorSensor(pin0, pin1);
    }

    @Override
    public void loop() {
        colorSensor.update();

        telemetry.addData("color",colorSensor.getColor());
        telemetry.addData("pin0",colorSensor.getPin0State());
        telemetry.addData("pin1",colorSensor.getPin1State());
        telemetry.update();
    }
}
