package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

import revAmped.components.GamepadDevices.Button;
import revAmped.linear.util.SelectLinear;

@Disabled
@TeleOp(name = "PortTester", group = "Test")
public class PortTester extends LinearOpMode {
    private Servo servo;
    private DcMotor motor;
    private AnalogInput analogInput;
    private DigitalChannel digitalChannel;

    SelectLinear selectLinear;

    private enum Hub {
        CONTROL,
        EXPANSION
    }
    private Hub hub = Hub.CONTROL;

    private enum Device {
        SERVO,
        MOTOR,
        DIGITAL,
        ANALOG
    }
    private Device device = Device.SERVO;

    private enum Port{
        P0,
        P1,
        P2,
        P3,
        P4,
        P5,
        P6,
        P7
    }
    private Port port = Port.P0;

    @Override
    public void runOpMode() throws InterruptedException {
        selectLinear = new SelectLinear(this);

        String[] hubOptions = new String[] {"Control","Expansion"};
        int hubIndex = 0;
        String[] deviceOptions = new String[] {"Servo","Motor","Digital","Analog"};
        int deviceIndex = 0;
        String[] portOptions = new String[] {"Port0","Port1","Port2","Port3","Port4","Port5","Port6","Port7"};
        int portIndex = 0;

        hubIndex = selectLinear.select(hubOptions, "Hub");
        deviceIndex = selectLinear.select(deviceOptions, "Device");
        portIndex = selectLinear.select(portOptions, "Port");

        if (hubIndex == 0) {
            hub = Hub.CONTROL;
        } else if (hubIndex == 1){
            hub = Hub.EXPANSION;
        }

        if (deviceIndex == 0) {
            device = Device.SERVO;
        } else if (deviceIndex == 1){
            device = Device.MOTOR;
        } else if (deviceIndex == 2) {
            device = Device.DIGITAL;
        } else if (deviceIndex == 3) {
            device = Device.ANALOG;
        }

        /*
        if (portIndex == 0) {
            port = Port.P0;
        } else if (portIndex == 1) {
            port = Port.P1;
        } else if (portIndex == 2) {
            port = Port.P2;
        } else if (portIndex == 3) {
            port = Port.P3;
        } else if (portIndex == 4) {
            port = Port.P4;
        } else if (portIndex == 5){
            port = Port.P5;
        }
         */

        String id = getID(portIndex);

        telemetry.addData("Hub",hubOptions[hubIndex]);
        telemetry.addData("Device",deviceOptions[deviceIndex]);
        telemetry.addData("Port",portOptions[portIndex]);
        telemetry.addData("ID",id);
        telemetry.update();

        waitForStart();

        if (device == Device.SERVO) {
            testServo(id);
        } else if (device == Device.MOTOR) {
            testMotor(id);
        } else if (device == Device.ANALOG) {
            testAnalog(id);
        } else if (device == Device.DIGITAL) {
            testDigital(id);
        }
    }

    public String getID(int portIndex) {
        String id = new String();

        if (device == Device.SERVO) {
            id = id + "s";
        } else if (device == Device.MOTOR) {
            id = id + "m";
        } else if (device == Device.DIGITAL) {
            id = id + "d";
        } else if (device == Device.ANALOG) {
            id = id + "a";
        }

        if (hub == Hub.CONTROL) {
            id = id + "c";
        } else if (hub == Hub.EXPANSION) {
            id = id + "e";
        }

        id = id + "p" + portIndex;

        return id;
    }

    public void testMotor(String id) {
        motor = hardwareMap.get(DcMotor.class, "id");
        long timestamp = 0;

        while (opModeIsActive()) {
            timestamp = System.currentTimeMillis();

            if (timestamp < 8000) {
                motor.setPower(0.5);
            }

            idle();
        }
    }

    public void testServo(String id) {
        servo = hardwareMap.get(Servo.class, id);
        long timeStamp = 0;
        int posJoy1 = (int) (servo.getPosition() * 255f);

        while (opModeIsActive()) {
            timeStamp = System.currentTimeMillis();

            if (gamepad1.x && Button.BTN_MINUS.canPress4Short(timeStamp)) {
                posJoy1 -= 1;
            } else if (gamepad1.b && Button.BTN_PLUS.canPress4Short(timeStamp)) {
                posJoy1 += 1;
            } else if (gamepad1.y && Button.BTN_MAX.canPress(timeStamp)) {
                posJoy1 = 255;
            } else if (gamepad1.a && Button.BTN_MIN.canPress(timeStamp)) {
                posJoy1 = 0;
            } else if (gamepad1.right_stick_button && Button.BTN_MID.canPress(timeStamp)) {
                posJoy1 = 128;
            }
            posJoy1 = Range.clip(posJoy1, 0, 255);
            servo.setPosition(posJoy1 / 255f);

            telemetry.addData("Servo", "servo0");
            telemetry.addData("Adjust", "+: B -: X Max: Y Min: A Mid: RStick");
            telemetry.addData("Position", Integer.toString(posJoy1));
            telemetry.update();
            idle();
        }
    }

    public void testDigital(String id) {
        digitalChannel = hardwareMap.get(DigitalChannel.class, id);
        digitalChannel.setMode(DigitalChannel.Mode.INPUT);

        while (opModeIsActive()) {
            telemetry.addData("State",digitalChannel.getState());
        }
    }

    public void testAnalog(String id) {
        analogInput = hardwareMap.get(AnalogInput.class, id);
        double voltage = 0;

        while (opModeIsActive()) {
            voltage = analogInput.getVoltage();

            telemetry.addData("Voltage",voltage);
            telemetry.update();
        }
    }
}
