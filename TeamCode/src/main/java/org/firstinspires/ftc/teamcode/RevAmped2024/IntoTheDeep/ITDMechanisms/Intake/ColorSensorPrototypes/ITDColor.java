package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes;

public interface ITDColor {
    enum DetectionColor {
        None,
        Blue,
        Yellow,
        Red
    }

    DetectionColor getColor();
}
