package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.Intake;

import revAmped.components.Drive.TeleOpMecanumDrive;
import revAmped.components.Misc.RevAmpedOpMode;

public class RobotRevAmpedDecodeOffSeason {
    public HslideMotor hslides;
    public Intake intake;
    public TeleOpMecanumDrive drivetrain;

    public RobotRevAmpedDecodeOffSeason(RevAmpedOpMode opMode) {

    }

    public void update() {
        hslides.update();
        intake.update();
    }
}
