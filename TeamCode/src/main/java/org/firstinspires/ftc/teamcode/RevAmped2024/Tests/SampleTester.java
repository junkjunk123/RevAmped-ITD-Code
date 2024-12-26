package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDColorSensor;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.GoBildaPinpointDriver;

import revAmped.components.CommandScheduler.ActionManager;

public class SampleTester extends LinearOpMode {
    private GoBildaPinpointDriver pinpoint;
    private ITDColorSensor colorSensor;
    private ActionManager actions;

    @Override
    public void runOpMode() throws InterruptedException {
        try {
            colorSensor = new ITDColorSensor(hardwareMap, "colorSensor", false);
        } catch (Exception e) {
            RobotLog.e(e.getMessage());
            telemetry.addData("colorSensor","missing");
        }

        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        } catch (Exception e) {
            RobotLog.e(e.getMessage());
            telemetry.addData("pinpoint","missing");
        }

        actions = new ActionManager();

        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0,0, AngleUnit.RADIANS, Math.PI));

        waitForStart();

        while(opModeIsActive()) {
            colorSensor.update();
            pinpoint.update(GoBildaPinpointDriver.readData.ONLY_UPDATE_HEADING);

            telemetry.addData("color", colorSensor.getColor().name());
            telemetry.addData("pinpoint", pinpoint.getHeading());
            telemetry.addData("actions",actions.getActions().toArray()[0].toString());
        }
    }
}
