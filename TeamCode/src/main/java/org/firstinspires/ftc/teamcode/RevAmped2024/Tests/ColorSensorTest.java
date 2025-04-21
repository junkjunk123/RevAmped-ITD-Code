package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor.DetectionColor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;

import revAmped.components.GamepadDevices.RevAmpedGamepad;
import revAmped.components.MathUtil.RGBValue;

@Config
@TeleOp(name = "ColorSensorTest", group = "Test")
//@Disabled
public class ColorSensorTest extends OpMode {
    //private RevColorSensorV3 colorSensor;
    private RobotRevampedITD robot;
    public static double redMin = 235, redMax = 243, red1Min = 10, red1Max = 40;
    public static double yellowMin = 55, yellowMax = 110;
    public static double blueMin = 185, blueMax = 210;
    private RobotRevampedITD.AllianceColor allianceColor = RobotRevampedITD.AllianceColor.None;
    private DcMotor intake;
    private RevAmpedGamepad gamepad_1;

    @Override
    public void init() {
        robot = new RobotRevampedITD(this);
        gamepad_1 = new RevAmpedGamepad(gamepad1);

        robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.INTAKE);
        robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.INTAKE);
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
    }

    @Override
    public void loop() {
        gamepad_1.update();
        robot.update();

        telemetry.addData("color",robot.colorSensor.getColor());
        telemetry.addData("hue2",robot.colorSensor.getHSVValues().getH());
        telemetry.addData("distance2",robot.colorSensor.getDistanceMM());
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
