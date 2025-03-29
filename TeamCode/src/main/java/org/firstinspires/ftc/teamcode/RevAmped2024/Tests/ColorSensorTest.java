package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor.DetectionColor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor.DetectionColor;

import revAmped.components.GamepadDevices.RevAmpedGamepad;
import revAmped.components.MathUtil.RGBValue;

@Config
@TeleOp(name = "ColorSensorTest", group = "Test")
//@Disabled
public class ColorSensorTest extends OpMode {
    //private RevColorSensorV3 colorSensor;
    private RevColorSensorV3 colorSensor2;
    public static double redMin = 235, redMax = 243, red1Min = 10, red1Max = 40;
    public static double yellowMin = 55, yellowMax = 110;
    public static double blueMin = 185, blueMax = 210;
    private RobotRevampedITD.AllianceColor allianceColor = RobotRevampedITD.AllianceColor.None;
    private DcMotor intake;
    private RevAmpedGamepad gamepad_1;

    @Override
    public void init() {
        intake = hardwareMap.get(DcMotor.class, "intake");
        gamepad_1 = new RevAmpedGamepad(gamepad1);
        /*
        RevColorSensorV3 colorSensor = null;
        try {
            colorSensor = hardwareMap.get(RevColorSensorV3.class,"Color");
        } catch (Exception e) {
            RobotLog.e("missing: color" + e.getMessage());
            telemetry.addLine("missing: color");
        }
        this.colorSensor = colorSensor;

         */

        RevColorSensorV3 colorSensor2 = null;
        try {
            colorSensor2 = hardwareMap.get(RevColorSensorV3.class,"Color2");
        } catch (Exception e) {
            RobotLog.e("missing: color2" + e.getMessage());
            telemetry.addLine("missing: color2");
        }
        this.colorSensor2 = colorSensor2;
    }

    @Override
    public void loop() {
        gamepad_1.update();
        double hue2 = new RGBValue(((NormalizedColorSensor) colorSensor2).getNormalizedColors()).toHSV().getH();
        boolean red2 = (hue2 >= redMin && hue2 <= redMax) || (hue2 >= red1Min && hue2 <= red1Max);
        boolean blue2 = hue2 >= blueMin && hue2 <= blueMax;
        boolean yellow2 = hue2 >= yellowMin && hue2 <= yellowMax;
        double distance2 = colorSensor2.getDistance(DistanceUnit.MM);

        telemetry.addData("color",updateColor(distance2, getSecondaryColor(hue2)));
        telemetry.addData("hue2",hue2-2);
        telemetry.addData("red2",red2);
        telemetry.addData("blue2",blue2);
        telemetry.addData("yellow2",yellow2);
        telemetry.addData("distance2",distance2);
        telemetry.update();

        if (gamepad1.left_trigger > 0.3f) {
            intake.setPower(-1f);
        }

        if (gamepad_1.a.isPress()) {
            allianceColor = RobotRevampedITD.AllianceColor.Blue;
        }

        if (gamepad_1.b.isPress()) {
            allianceColor = RobotRevampedITD.AllianceColor.Red;
        }

        if (gamepad_1.x.isPress()) {
            allianceColor = RobotRevampedITD.AllianceColor.None;
        }
    }

    public DetectionColor getSecondaryColor(double hue2) {
        hue2 = hue2 - 2;
        boolean red2 = (hue2 >= redMin && hue2 <= redMax) || (hue2 >= red1Min && hue2 <= red1Max);
        boolean blue2 = hue2 >= blueMin && hue2 <= blueMax;
        boolean yellow2 = hue2 >= yellowMin && hue2 <= yellowMax;

        if (red2) {
            return DetectionColor.Red;
        } else if (blue2) {
            return DetectionColor.Blue;
        } else if (yellow2) {
            return DetectionColor.Yellow;
        } else {
            return DetectionColor.None;
        }
    }

    public DetectionColor updateColor(double distance, DetectionColor secondaryColor) {
        if (distance < 152 && distance > 0) {
            return secondaryColor;
        } else {
            return DetectionColor.None;
        }
    }
}
