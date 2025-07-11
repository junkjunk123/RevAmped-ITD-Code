package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms;

import revAmped.components.GamepadDevices.RevAmpedGamepad;
import revAmped.components.Misc.OpModeType;
import revAmped.components.Misc.RevAmpedOpMode;

public class OffSeasonTeleOp extends RevAmpedOpMode {
    public RobotRevAmpedDecodeOffSeason robot;
    private RevAmpedGamepad gamepad_1;
    private RevAmpedGamepad gamepad_2;

    @Override
    public void RevAmpedInit() {
        robot = new RobotRevAmpedDecodeOffSeason(this, RobotRevAmpedDecodeOffSeason.AllianceColor.None);
        gamepad_1 = new RevAmpedGamepad(gamepad1);
        gamepad_2 = new RevAmpedGamepad(gamepad2);
    }

    @Override
    public void RevAmpedLoop() {
        robot.drivetrain.arcadeDrive(gamepad_1, false);

        if (gamepad_2.dpad_down.isPress()) {
            robot.toggleAllianceColor();
        }

        if (gam)
    }

    @Override
    public void update() {
        robot.update();
        gamepad_1.update();
        gamepad_2.update();
    }

    @Override
    public RobotRevAmpedDecodeOffSeason.OpModeType getOpModeType() {
        return RobotRevAmpedDecodeOffSeason.OpModeType.TELEOP;
    }
}
