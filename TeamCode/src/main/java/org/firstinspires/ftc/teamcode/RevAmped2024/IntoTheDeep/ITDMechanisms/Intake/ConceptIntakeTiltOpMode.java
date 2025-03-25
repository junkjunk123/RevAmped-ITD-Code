package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import revAmped.components.Hardware.HwServo2;

public class ConceptIntakeTiltOpMode extends OpMode {
    private ConceptIntakeTiltServo intakeTilt;

    @Override
    public void init() {
        intakeTilt = new ConceptIntakeTiltServo(hardwareMap, "intakeTilt", true);
    }

    @Override
    public void loop() {
        intakeTilt.setCurrentState(ConceptIntakeTiltServo.IntakeTiltState.INTAKE);
        intakeTilt.update();
    }
}
