package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTurretServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.GyroHandler;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDRevAmpedOpMode;

import revAmped.components.Hardware.HwAnalogEncoder;

@Disabled
@TeleOp(name = "ArmVoltageTransferTest", group = "Test")
public class ArmVoltageTransferTest extends ITDRevAmpedOpMode {
    private DepoArmServo armServo;
    private DepoWristServo wristServo;
    private DepoTiltServo tiltServo;
    private DepoTurretServo turretServo;
    private DepoClawServo clawServo;
    private DepositionArm depositionArm;

    @Override
    public RobotRevampedITD.OpModeType getOpModeType() {
        return RobotRevampedITD.OpModeType.TELEOP_TEST;
    }

    @Override
    public void RevAmpedInit() {
        armServo = new DepoArmServo(hardwareMap, "depoArm", true, DepoArmServo.ArmState.SPECIMEN_INTAKE,
                new HwAnalogEncoder(hardwareMap, "armVoltage")
        );
        wristServo = new DepoWristServo(hardwareMap, "depoWrist", true, DepoWristServo.WristState.SPEC_INTAKE);
        tiltServo = new DepoTiltServo(hardwareMap, "depoTilt", true, DepoTiltServo.TiltState.SPECIMEN_INTAKE);
        turretServo = new DepoTurretServo(hardwareMap, "depoTurret", true, DepoTurretServo.TurretState.NEUTRAL);
        clawServo = new DepoClawServo(hardwareMap, "depoClaw",true, DepoClawServo.ClawState.OPEN);
        depositionArm = new DepositionArm(clawServo, tiltServo, armServo, wristServo, turretServo, scheduler.delays);
    }

    @Override
    public void RevAmpedStart() {
        depositionArm.transfer();
    }

    @Override
    public void RevAmpedLoop() {
        if (armServo.reached(DepoArmServo.ArmVoltageState.TRANSFER)) {
            clawServo.close();
        }

        telemetry.addData("approxTravelTime",armServo.getApproxTravelTime());
        telemetry.addData("timeSinceTravelStart (ms)",armServo.millisSinceTravelStart());
        telemetry.addData("voltage",armServo.getVoltage());
        telemetry.addData("reached (Time-Based)",armServo.reachedTimeBased(DepoArmServo.ArmState.TRANSFER));
        telemetry.addData("reached (Voltage-Based)",armServo.reached(DepoArmServo.ArmVoltageState.TRANSFER));
        telemetry.update();
    }

    @Override
    public void update() {
        armServo.update();
        tiltServo.update();
        clawServo.update();
        turretServo.update();
        wristServo.update();
    }
}
