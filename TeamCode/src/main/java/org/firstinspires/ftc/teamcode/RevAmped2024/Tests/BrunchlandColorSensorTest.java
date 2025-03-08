package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDBrushlandColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDColorStates;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.Scheduler;
import revAmped.components.Hardware.HwSwitch;

@TeleOp(name = "SensorBrushlandColor", group = "Test")
public class BrunchlandColorSensorTest extends OpMode {
    private ITDColorStates colorSensor;

    @Override
    public void init() {
        HwSwitch pin0 = new HwSwitch(hardwareMap, "pin0",true, false);
        HwSwitch pin1 = new HwSwitch(hardwareMap, "pin1",true,false);
        HwSwitch pin2 = new HwSwitch(hardwareMap, "pin2", true, false);
        HwSwitch pin3 = new HwSwitch(hardwareMap, "pin3", true, false);
        ITDBrushlandColorSensor colorSensor = new ITDBrushlandColorSensor(pin0, pin1);
        ITDBrushlandColorSensor secondaryColorSensor = new ITDBrushlandColorSensor(pin2, pin3);
        this.colorSensor = new ITDColorStates(colorSensor, secondaryColorSensor);
    }

    @Override
    public void loop() {
        colorSensor.update();

        telemetry.addData("color",colorSensor.getColor());
        telemetry.addData("pin0",colorSensor.getColorSensor().getPin0State());
        telemetry.addData("pin1",colorSensor.getColorSensor().getPin1State());
        telemetry.addData("pin2",colorSensor.getSecondaryColorSensor().getPin0State());
        telemetry.addData("pin3",colorSensor.getSecondaryColorSensor().getPin1State());
        telemetry.update();
    }
}
