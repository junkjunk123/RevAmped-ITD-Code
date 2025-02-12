package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDColorSensor;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.Scheduler;

@TeleOp(name = "SensorBrushlandColor", group = "Test")
public class BrunchlandColorSensorTest extends OpMode {
    private DigitalChannel pin0;
    private DigitalChannel pin1;
    private boolean firstTime = true;
    private Scheduler scheduler;
    private DcMotor intake;
    private Servo trapdoor;

    @Override
    public void init() {
        pin0 = hardwareMap.get(DigitalChannel.class, "pin0");
        pin1 = hardwareMap.get(DigitalChannel.class, "pin1");
        intake = hardwareMap.get(DcMotor.class, "motor_rb");
        scheduler = new Scheduler();
        trapdoor = hardwareMap.get(Servo.class,"trapdoor");
        trapdoor.setPosition(191/255f);
        intake.setPower(1f);
    }

    @Override
    public void loop() {
        scheduler.update();

        ITDColorSensor.DetectionColor color;

        if (pin1.getState() && pin0.getState()) {
            color = ITDColorSensor.DetectionColor.Yellow;
        } else if (pin1.getState() && !pin0.getState()) {
            color = ITDColorSensor.DetectionColor.Red;
        } else if (!pin1.getState() && pin0.getState()) {
            color = ITDColorSensor.DetectionColor.Blue;
        } else {
            color = ITDColorSensor.DetectionColor.None;
        }

        if (firstTime) {
            scheduler.delays.add(new Delay(() -> color == ITDColorSensor.DetectionColor.Blue, () -> {
                trapdoor.setPosition(224/255f);
            }));
        }

        telemetry.addData("color",color.name());
        telemetry.addData("pin0",pin0.getState());
        telemetry.addData("pin1",pin1.getState());
        telemetry.update();

        try {
            Thread.sleep(5);
        } catch (InterruptedException e) {
            throw new RuntimeException(e);
        }
    }
}
