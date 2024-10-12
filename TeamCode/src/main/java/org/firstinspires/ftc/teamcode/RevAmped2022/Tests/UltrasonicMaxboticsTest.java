package org.firstinspires.ftc.teamcode.RevAmped2022.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;

import java.text.DecimalFormat;

import revAmped.components.GamepadDevices.Button;

@TeleOp(name = "UltrasonicMaxboticsTest", group = "Test")
@Disabled
public class UltrasonicMaxboticsTest extends LinearOpMode {

    private AnalogInput analog;

    private float maxSonarDistance = 0;
    private float minSonarDistance = Float.MAX_VALUE;
    private float totalSonarDistance = 0;
    private int numSonarDistance = 0;

    private final static DecimalFormat numberFormatter = new DecimalFormat("#.###");

    @Override
    public void runOpMode() throws InterruptedException {
        analog = hardwareMap.get(AnalogInput.class, "servo0_analog");

        telemetry.addData(">>", "Press start to continue");
        telemetry.update();

        waitForStart();
        while(opModeIsActive()) {
            long timeStamp = System.currentTimeMillis();

            if (gamepad1.start && Button.BTN_START.canPress(timeStamp)) {
                numSonarDistance = 0;
                maxSonarDistance = 0;
                minSonarDistance = Float.MAX_VALUE;
                totalSonarDistance = 0;
            }

            numSonarDistance++;

            float volt = (float) analog.getVoltage();
            telemetry.addData("Analog Voltage", numberFormatter.format(volt));

            float sonarDistance = (float) (((volt*6f*1024f/2.7f)-300f)/25.4f);
            //float sonarActualDistance = (float) (0.9829f * sonarDistance -0.5991);

            totalSonarDistance += sonarDistance;
            maxSonarDistance = Float.max(maxSonarDistance, sonarDistance);
            minSonarDistance = Float.min(minSonarDistance, sonarDistance);

            telemetry.addData("Avg Sonar inch", numberFormatter.format(totalSonarDistance/numSonarDistance));
            telemetry.addData("Max Sonar inch", numberFormatter.format(maxSonarDistance));
            telemetry.addData("Min Sonar inch", numberFormatter.format(minSonarDistance));
            telemetry.addData("Num Sonar inch", numSonarDistance);
            telemetry.update();
            //idle();

            Thread.sleep(200);
        }
    }
}
