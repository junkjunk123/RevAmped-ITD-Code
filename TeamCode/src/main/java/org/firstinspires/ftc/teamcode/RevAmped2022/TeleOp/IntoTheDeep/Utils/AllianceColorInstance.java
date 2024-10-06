package org.firstinspires.ftc.teamcode.RevAmped2022.TeleOp.IntoTheDeep.Utils;

import revAmped.components.ITDMechanisms.RobotRevampedITD;

public class AllianceColorInstance {
    private static RobotRevampedITD.AllianceColor allianceColor = RobotRevampedITD.AllianceColor.None;

    public static void setAllianceColor(RobotRevampedITD.AllianceColor allianceColor) {
        AllianceColorInstance.allianceColor = allianceColor;
    }

    public static RobotRevampedITD.AllianceColor getAllianceColor() {
        return allianceColor;
    }

    public static void reset() {
        allianceColor = RobotRevampedITD.AllianceColor.None;
    }
}
