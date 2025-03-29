package revAmped.components.Hardware;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.List;

import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.CommandScheduler.Scheduler;

public abstract class Robot {
    public interface OpModeType {
        boolean isTeleOp();
        boolean isAuto();
        boolean isTest();
        default boolean moveInInit() {
            return isAuto() || isTest();
        }
    }

    public interface CycleState {}

    public enum AllianceColor {
        None,
        Blue,
        Red
    }

    protected AllianceColor allianceColor;
    protected final OpModeType opModeType;
    public static Telemetry telemetry;
    public static DelayManager delays;
    public List<LynxModule> allHubs;

    public Robot(OpMode opMode, OpModeType opModeType, DelayManager delays, AllianceColor allianceColor) {
        this.opModeType = opModeType;
        Robot.telemetry = opMode.telemetry;
        Robot.delays = delays;
        this.allianceColor = allianceColor;
    }

    public OpModeType getOpModeType() {
        return opModeType;
    }

    public AllianceColor getAllianceColor() {
        return allianceColor;
    }

    public abstract String[] getServoTypes();

    public void initialize(OpMode op) {
        HardwareMap hardwareMap = op.hardwareMap;
        hardwareMap.logDevices();
        allHubs = hardwareMap.getAll(LynxModule.class);
        int numberMissing = 0;
        numberMissing = autoInit(op, numberMissing);
        numberMissing = initSensors(op, numberMissing);

        if (opModeType.moveInInit()) {
            numberMissing = initServos(op, numberMissing);
            numberMissing = initMotors(op, numberMissing);
        }

        setBulkReadManual();

        if (numberMissing > 0) {
            telemetry.addData("Missing Devices", numberMissing);
        }
        telemetry.update();
    }

    public abstract void start();
    public abstract void close();

    public void update() {
        clearBulkCache();
    }

    public abstract int initServos(OpMode op, int numberMissing);
    public abstract int initMotors(OpMode op, int numberMissing);
    public abstract int initSensors(OpMode op, int numberMissing);
    public abstract int autoInit(OpMode op, int numberMissing);

    /**
     * set the bulk read mode to manual.  You must call #clearBulkCache() at the
     * beginning of the loop
     *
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

    /**
     * set the bulk read mode.  Default to OFF
     *
     * @param mode bulk read mode
     */

    public void setBulkReadMode(LynxModule.BulkCachingMode mode) {
        for (LynxModule module : allHubs) {
            module.setBulkCachingMode(mode);
        }
    }
}
