package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

public interface Constants {
    int HSLIDE_MAX_EXTENSION = 1, HSLIDE_TICKS_PER_INCH = 25;
    DcMotorSimple.Direction HSLIDE_DIRECTION = DcMotorSimple.Direction.REVERSE;
    float INTAKE_ARM_TRANSFER = 0f, INTAKE_ARM_INTAKE = 0f, INTAKE_ARM_DROP_TO_HUMAN_PLAYER = 0f;
    float INTAKE_TILT_TRANSFER = 0f, INTAKE_TILT_INTAKE = 0f, INTAKE_TILT_DROP_TO_HUMAN_PLAYER = 0f;
    float INTAKE_WRIST_TRANSFER = 0f, INTAKE_WRIST_INTAKE = 0f, INTAKE_WRIST_DROP_TO_HUMAN_PLAYER = 0f;
    float INTAKE_TURRET_NEUTRAL = 0f, INTAKE_TURRET_DROP_TO_HUMAN_PLAYER = 0f;
    float DEPO_CLAW_OPEN = 0f, DEPO_CLAW_CLOSE = 0f, DEPO_CLAW_FULL_CLOSED = 0f;
    float INTAKE_WRIST_45 = 0f, INTAKE_WRIST_135 = 0f, INTAKE_WRIST_PERP = 0f;
    float COLOR_SENSOR_MAX_DISTANCE = 3;
}
