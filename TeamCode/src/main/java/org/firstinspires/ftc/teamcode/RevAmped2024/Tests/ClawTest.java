package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import java.text.DecimalFormat;

import revAmped.components.GamepadDevices.Button;
import revAmped.components.GamepadDevices.RevAmpedGamepad;

@Disabled
@Config
@TeleOp(name = "ClawTest", group = "Test")
public class ClawTest extends LinearOpMode {
    private Servo servo;
    private AnalogInput analog;
    private final static DecimalFormat numberFormatter = new DecimalFormat("#.###");
    private boolean updateValue = true;
    private boolean clawClosed = false;
    private boolean hasSample = false;

    @Override
    public void runOpMode() throws InterruptedException {
        servo = hardwareMap.get(Servo.class, "servo");
        analog = hardwareMap.get(AnalogInput.class, "servo0_analog");

        telemetry.addData(">>", "Press start to continue");
        telemetry.update();

        servo.setPosition(ITDConstants.DEPO_CLAW_OPEN);
        waitForStart();
        while(opModeIsActive()) {
            long timestamp = System.currentTimeMillis();

            if (gamepad1.a && Button.BTN_MID.canPress(timestamp)) {
                servo.setPosition(ITDConstants.DEPO_CLAW_OPEN);
                updateValue = true;
                clawClosed = false;
            }

            if (gamepad1.b && Button.BTN_MAX.canPress(timestamp)) {
                servo.setPosition(ITDConstants.DEPO_CLAW_LOOSE_CLOSED);
                updateValue = true;
                clawClosed = true;
            }

            if (updateValue) {
                hasSample = hasSample();
            }

            //LOOSE: 1.33
            //Full: 1.32

            telemetry.addData("Servo", "servo0");
            telemetry.addData("Adjust", "+: B -: X Max: Y Min: A Mid: RStick");
            telemetry.addData("hasSample",hasSample);
            telemetry.addData("analog",analog.getVoltage());
            telemetry.update();
            idle();
        }
    }

    private boolean hasSample() {
        if (!clawClosed) {
            return false;
        } else {
            return analog.getVoltage() > 1.33;
        }
    }
}
