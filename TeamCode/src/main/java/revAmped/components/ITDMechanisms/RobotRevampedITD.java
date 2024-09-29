package revAmped.components.ITDMechanisms;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcontroller.external.samples.SensorSparkFunOTOS;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.List;

import revAmped.components.ITDMechanisms.Webcam.ITDWebcam;

public class RobotRevampedITD {
    protected Telemetry telemetry;

    public final DcMotorEx driveLeftFront;
    public final DcMotorEx driveLeftBack;
    public final DcMotorEx driveRightFront;
    public final DcMotorEx driveRightBack;

    public List<LynxModule> allHubs;

    public final ITDWebcam webcam;

    public final AnalogInput leftDistanceSensor;
    public final AnalogInput rightDistanceSensor;

    public final SparkFunOTOS otos;

    public RobotRevampedITD(OpMode op) {
        int numberMissing = 0;
        HardwareMap hardwareMap = op.hardwareMap;
        this.telemetry = op.telemetry;

        hardwareMap.logDevices();

        allHubs = hardwareMap.getAll(LynxModule.class);

        DcMotorEx driveLeftFront = null;
        try {
            driveLeftFront = hardwareMap.get(DcMotorEx.class, "motor_lf");
        } catch (Exception e) {
            RobotLog.e("missing: motor_lf " + e.getMessage());
            telemetry.addLine("missing: motor lf");
            numberMissing++;
        }
        this.driveLeftFront = driveLeftFront;

        DcMotorEx driveLeftBack = null;
        try {
            driveLeftBack = hardwareMap.get(DcMotorEx.class, "motor_lb");
        } catch (Exception e) {
            RobotLog.e("missing: motor_lb " + e.getMessage());
            telemetry.addLine("missing: motor lb");
            numberMissing++;
        }
        this.driveLeftBack = driveLeftBack;

        DcMotorEx driveRightFront = null;
        try {
            driveRightFront = hardwareMap.get(DcMotorEx.class, "motor_rf");
        } catch (Exception e) {
            RobotLog.e("missing: motor_rf " + e.getMessage());
            telemetry.addLine("missing: motor rf");
            numberMissing++;
        }
        this.driveRightFront = driveRightFront;

        DcMotorEx driveRightBack = null;
        try {
            driveRightBack = hardwareMap.get(DcMotorEx.class, "motor_rb");
        } catch (Exception e) {
            RobotLog.e("missing: motor_rb" + e.getMessage());
            telemetry.addLine("missing: motor rb");
            numberMissing++;
        }
        this.driveRightBack = driveRightBack;

        ITDWebcam webcam = null;
        try {
            webcam = hardwareMap.get(ITDWebcam.class,"webcam");
        } catch (Exception e) {
            RobotLog.e("missing: webcam" + e.getMessage());
            telemetry.addLine("missing: webcam");
            numberMissing++;
        }
        this.webcam = webcam;

        SparkFunOTOS otos = null;
        try {
            otos = hardwareMap.get(SparkFunOTOS.class, "otos");
        } catch (Exception e) {
            RobotLog.e("missing: otos" + e.getMessage());
            telemetry.addLine("missing: otos");
            numberMissing++;
        }
        this.otos = otos;

        leftDistanceSensor = null;
        rightDistanceSensor = null;
    }

    /**
     * set the bulk read mode.  Default to OFF
     * @param mode bulk read mode
     */
    public void setBulkReadMode(LynxModule.BulkCachingMode mode) {
        for (LynxModule module : allHubs) {
            module.setBulkCachingMode(mode);
        }
    }

    /**
     * set the bulk read mode to manual.  You must call #clearBulkCache() at the
     * beginning of the loop
     * @see #clearBulkCache()
     */
    public void setBulkReadManual() {
        setBulkReadMode(LynxModule.BulkCachingMode.MANUAL);
    }

    /**
     * Will run one bulk read per cycle,
     * even as frontLeftMotor.getPosition() is called twice
     * because the caches are being handled manually and cleared
     * once a loop
     */
    public void clearBulkCache() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }

    public void close() {
        webcam.close();
        RobotLog.vv("Close", "Stopped");
    }

    public void prepareForTeleOp() {
        retract();
        close();
    }

    public void retract() {}
}
