package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;

@TeleOp(name = "SwitchTest", group = "Test")
//@Disabled
public class SwitchTest extends LinearOpMode {

    private DigitalChannel digital;

    @Override
    public void runOpMode() throws InterruptedException {
        digital = hardwareMap.get(DigitalChannel.class, "switch");

        telemetry.addData(">>", "Press start to continue");
        telemetry.update();

        waitForStart();
        while(opModeIsActive()) {
            long timeStamp = System.currentTimeMillis();

            telemetry.addData("switch", digital.getState());

            telemetry.update();
            idle();
        }
    }
}
