package org.firstinspires.ftc.teamcode.RevAmped2022.Tests;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.text.DecimalFormat;

import revAmped.components.Button;

@TeleOp(name = "UltrasonicMaxboticsOctoTest", group = "Test")
@Disabled
public class UltrasonicMaxboticsOctoTest extends LinearOpMode {

    private final int PWM_MAXBOTICS  = 7; // Pulse Width Decoder for Maxbotics Ultrasonic sensor

    // Declare the OctoQuad object and members to store encoder positions and velocities
    private OctoQuad    octoquad;

    private float maxSonarDistance = 0;
    private float minSonarDistance = Float.MAX_VALUE;
    private float totalSonarDistance = 0;
    private int numSonarDistance = 0;
    private int numZeroDistance = 0;

    private final static DecimalFormat numberFormatter = new DecimalFormat("#.##");

    @Override
    public void runOpMode() throws InterruptedException {
        // Connect to OctoQuad by referring to its name in the Robot Configuration.
        octoquad = hardwareMap.get(OctoQuad.class, "octoquad");

        // Set all the encoder inputs to zero
        octoquad.resetAllPositions();

        // By setting these values to new Gamepad(), they will default to all
        // boolean values as false and all float values as 0
        Gamepad currentGamepad1 = new Gamepad();
        Gamepad currentGamepad2 = new Gamepad();

        Gamepad previousGamepad1 = new Gamepad();
        Gamepad previousGamepad2 = new Gamepad();


        // Read the Firmware Revision number from the OctoQuad and display it as telemetry.
        telemetry.addData("OctoQuad Firmware Version ", octoquad.getFirmwareVersion());

        telemetry.addData(">>", "Press start to continue");
        telemetry.update();

        waitForStart();

        while(opModeIsActive()) {
            long timeStamp = System.currentTimeMillis();

            // Store the gamepad values from the previous loop iteration in
            // previousGamepad1/2 to be used in this loop iteration.
            // This is equivalent to doing this at the end of the previous
            // loop iteration, as it will run in the same order except for
            // the first/last iteration of the loop.
            previousGamepad1.copy(currentGamepad1);
            previousGamepad2.copy(currentGamepad2);

            // Store the gamepad values from this loop iteration in
            // currentGamepad1/2 to be used for the entirety of this loop iteration.
            // This prevents the gamepad values from changing between being
            // used and stored in previousGamepad1/2.
            currentGamepad1.copy(gamepad1);
            currentGamepad2.copy(gamepad2);

            if (currentGamepad1.start && !previousGamepad1.start) {
                numSonarDistance = 0;
                maxSonarDistance = 0;
                minSonarDistance = Float.MAX_VALUE;
                totalSonarDistance = 0;

                // Reset the position of all encoders to zero.
                octoquad.resetAllPositions();
            }

            int[] positions = octoquad.readAllPositions();
            float sonarDistance = (float) (positions[PWM_MAXBOTICS]/25.4f);
            //float sonarActualDistance = (float) (0.9829f * sonarDistance -0.5991);

            if (sonarDistance == 0) {
                numZeroDistance++;
                Thread.sleep(20);
                continue;
            }

            numSonarDistance++;

            totalSonarDistance += sonarDistance;
            maxSonarDistance = Float.max(maxSonarDistance, sonarDistance);
            minSonarDistance = Float.min(minSonarDistance, sonarDistance);

            telemetry.addData("Avg Sonar inch", numberFormatter.format(totalSonarDistance/numSonarDistance));
            telemetry.addData("Max Sonar inch", numberFormatter.format(maxSonarDistance));
            telemetry.addData("Min Sonar inch", numberFormatter.format(minSonarDistance));
            telemetry.addData("Num Sample", numSonarDistance);
            telemetry.addData("Num Zero", numZeroDistance);
            telemetry.update();
            //idle();

            Thread.sleep(200);
        }
    }
}
