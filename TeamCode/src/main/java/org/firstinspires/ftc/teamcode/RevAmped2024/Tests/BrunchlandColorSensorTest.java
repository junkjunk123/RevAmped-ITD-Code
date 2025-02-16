package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDBrushlandColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDColorSensor;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.Scheduler;
import revAmped.components.Hardware.HwSwitch;

@TeleOp(name = "SensorBrushlandColor", group = "Test")
public class BrunchlandColorSensorTest extends OpMode {
    private HwSwitch pin0;
    private HwSwitch pin1;
    private ITDBrushlandColorSensor colorSensor;

    @Override
    public void init() {
        pin0 = new HwSwitch(hardwareMap, "pin0",true, false);
        pin1 = new HwSwitch(hardwareMap, "pin1",true,false);
        colorSensor = new ITDBrushlandColorSensor(pin0, pin1);
    }

    @Override
    public void loop() {
        colorSensor.update();

        telemetry.addData("color",colorSensor.getColor());
        telemetry.addData("pin0",colorSensor.getPin0State());
        telemetry.addData("pin1",colorSensor.getPin1State());
    }
}
