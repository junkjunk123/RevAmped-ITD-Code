package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.Intake;

import java.util.List;

import revAmped.components.CommandScheduler.Scheduler;
import revAmped.components.Drive.TeleOpMecanumDrive;
import revAmped.components.Misc.RevAmpedOpMode;

public class RobotRevAmpedDecodeOffSeason {
    public HslideMotor hslides;
    public Intake intake;
    public TeleOpMecanumDrive drivetrain;
    private final List<LynxModule> allHubs;
    private final Scheduler scheduler;

    public enum AllianceColor {
        None,
        Blue,
        Red
    }
    private AllianceColor allianceColor;

    public RobotRevAmpedDecodeOffSeason(RevAmpedOpMode opMode, AllianceColor allianceColor) {
        this.allianceColor = allianceColor;
        scheduler = opMode.scheduler;
        HardwareMap hardwareMap = opMode.hardwareMap;
        allHubs = hardwareMap.getAll(LynxModule.class);
        hslides = new HslideMotor(hardwareMap, "hslides", DcMotorSimple.Direction.FORWARD, null, null);
        intake = new Intake(scheduler, hardwareMap, "intakeArm", "intakeTilt", "intakeWrist",
                "intakeTurret","intakeClaw","clawVoltage");
        drivetrain = new TeleOpMecanumDrive(opMode, DcMotorSimple.Direction.FORWARD, DcMotorSimple.Direction.FORWARD, DcMotorSimple.Direction.FORWARD, DcMotorSimple.Direction.FORWARD);
        setBulkReadMode(LynxModule.BulkCachingMode.MANUAL);
    }

    public void update() {
        clearBulkCache();
        hslides.update();
        intake.update();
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
}
