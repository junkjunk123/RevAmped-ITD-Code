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
    ITDBrushlandColorSensor colorSensor;
    ITDBrushlandColorSensor secondaryColorSensor;

    @Override
    public void init() {
        HwSwitch pin0 = new HwSwitch(hardwareMap, "pin0",true, false);
        HwSwitch pin1 = new HwSwitch(hardwareMap, "pin1",true,false);
        HwSwitch pin2 = new HwSwitch(hardwareMap, "pin2", true, false);
        HwSwitch pin3 = new HwSwitch(hardwareMap, "pin3", true, false);
        colorSensor = new ITDBrushlandColorSensor(pin0, pin1);
        secondaryColorSensor = new ITDBrushlandColorSensor(pin2, pin3);
    }

    @Override
    public void loop() {
        colorSensor.update();
        secondaryColorSensor.update();

        telemetry.addData("color",getColor(colorSensor.getColor(), secondaryColorSensor.getColor()));
        telemetry.addData("pin0",colorSensor.getPin0State());
        telemetry.addData("pin1",colorSensor.getPin1State());
        telemetry.addData("pin2",secondaryColorSensor.getPin0State());
        telemetry.addData("pin3",secondaryColorSensor.getPin1State());
        telemetry.update();
    }

    private ITDColorSensor.DetectionColor getColor(ITDColorSensor.DetectionColor leftColor, ITDColorSensor.DetectionColor rightColor) {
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
