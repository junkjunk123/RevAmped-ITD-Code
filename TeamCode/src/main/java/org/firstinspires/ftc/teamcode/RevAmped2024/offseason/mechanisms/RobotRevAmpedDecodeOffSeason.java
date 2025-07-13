package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.Intake;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeTurretServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeWristServo;

import java.util.List;

import revAmped.components.CommandScheduler.Scheduler;
import revAmped.components.Drive.TeleOpMecanumDrive;
import revAmped.components.Misc.Globals;
import revAmped.components.Misc.OpModeType;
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

    public enum OpModeType implements revAmped.components.Misc.OpModeType {
        TELEOP,
        AUTO,
        TEST;

        @Override
        public boolean isTeleOp() {
            return this == TELEOP;
        }

        @Override
        public boolean isAuto() {
            return this == AUTO;
        }

        @Override
        public boolean isTest() {
            return this == TEST;
        }
    }

    private OpModeType opModeType;

    public RobotRevAmpedDecodeOffSeason(RevAmpedOpMode opMode, AllianceColor allianceColor) {
        scheduler = opMode.scheduler;
        HardwareMap hardwareMap = opMode.hardwareMap;
        opModeType = (OpModeType) opMode.getOpModeType();
        allHubs = hardwareMap.getAll(LynxModule.class);
        hslides = new HslideMotor(hardwareMap, "hslides", Constants.HSLIDE_DIRECTION, null, null);
        intake = new Intake(scheduler, hardwareMap, "intakeArm", "intakeTilt", "intakeWrist",
                "intakeTurret","intakeClaw","clawVoltage");
        intake.setAllianceColor(allianceColor);
        drivetrain = new TeleOpMecanumDrive(opMode, DcMotorSimple.Direction.FORWARD, DcMotorSimple.Direction.FORWARD, DcMotorSimple.Direction.FORWARD, DcMotorSimple.Direction.FORWARD);
        setBulkReadMode(LynxModule.BulkCachingMode.MANUAL);
        Globals.testing = false;
    }

    public void update() {
        clearBulkCache();
        hslides.update();
        intake.update();
    }

    public void setBulkReadMode(LynxModule.BulkCachingMode mode) {
        for (LynxModule module : allHubs) {
            module.setBulkCachingMode(mode);
        }
    }

    public void clearBulkCache() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }

    public AllianceColor getAllianceColor() {
        return intake.getAllianceColor();
    }

    public void setAllianceColor(AllianceColor allianceColor) {
        intake.setAllianceColor(allianceColor);
    }

    public void toggleAllianceColor() {
        int allianceColorOrdinal = intake.getAllianceColor().ordinal() % 3;
        intake.setAllianceColor(AllianceColor.values()[allianceColorOrdinal]);
    }

    public IntakeClawServo intakeClaw() {
        return intake.servos.claw();
    }

    public IntakeWristServo intakeWrist() {
        return intake.servos.wrist();
    }

    public IntakeTurretServo intakeTurret() {
        return intake.servos.turret();
    }

    public IntakeTiltServo intakeTilt() {
        return intake.servos.tilt();
    }

    public IntakeArmServo intakeArm() {
        return intake.servos.arm();
    }
}
