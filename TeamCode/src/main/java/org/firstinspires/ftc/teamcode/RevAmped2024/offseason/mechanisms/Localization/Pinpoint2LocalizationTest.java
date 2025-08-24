package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Localization;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.localization.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Localization.GoBildaPinpointDriver.Register;

@Config
@TeleOp
public class Pinpoint2LocalizationTest extends OpMode {
    private GoBildaPinpointDriver pinpoint;
    private Pose pose;
    private Quaternion orientation;

    GoBildaPinpointDriver.Register[] defaultRegisters = {
            Register.DEVICE_STATUS,
            Register.LOOP_TIME,
            Register.X_ENCODER_VALUE,
            Register.Y_ENCODER_VALUE,
            Register.X_POSITION,
            Register.Y_POSITION,
            Register.H_ORIENTATION,
            Register.QUATERNION_W,
            Register.QUATERNION_X,
            Register.QUATERNION_Y,
            Register.QUATERNION_Z
    };

    @Override
    public void init() {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        pinpoint.setBulkReadScope(defaultRegisters);
        pinpoint.setErrorDetectionType(GoBildaPinpointDriver.ErrorDetectionType.CRC);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setOffsets(0.75, -6.6, DistanceUnit.INCH);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.doInitialize();
        pinpoint.resetPosAndIMU();
    }

    @Override
    public void loop() {
        pinpoint.update();
        pose = getPose();
        orientation = getCurrentRotation();
        telemetry.addData("refreshRate",pinpoint.getFrequency());
        telemetry.addData("pose",pose);
        telemetry.addData("orientation",orientation);
    }

    public Pose getPose() {
        Pose2D pos = pinpoint.getPosition();
        return new Pose(pos.getX(DistanceUnit.INCH), pos.getY(DistanceUnit.INCH), pos.getHeading(AngleUnit.RADIANS));
    }

    public Quaternion getCurrentRotation() {
        return pinpoint.getQuaternion();
    }
}
