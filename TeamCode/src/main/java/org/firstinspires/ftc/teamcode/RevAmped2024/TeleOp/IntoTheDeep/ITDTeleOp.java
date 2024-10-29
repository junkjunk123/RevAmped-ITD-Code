package org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.Delays.DelayManager2;
import revAmped.components.ITDMechanisms.ITDRevAmpedGamepad;
import revAmped.components.ITDMechanisms.Intake.Intake;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.components.GamepadDevices.RevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

@TeleOp(name = "ITD TeleOp", group = "Game")
public class ITDTeleOp extends OpMode {
    private RobotRevampedITD robot;
    private Intake intake;
    private ITDRevAmpedGamepad gamepad_1;
    private ITDRevAmpedGamepad gamepad_2;
    private DelayManager2 delays;

    @Override
    public void init() {
        robot = new RobotRevampedITD(this, AllianceColorInstance.getAllianceColor());
        gamepad_1 = new ITDRevAmpedGamepad(gamepad1);
        gamepad_2 = new ITDRevAmpedGamepad(gamepad2);
        delays = new DelayManager2();
        intake = new Intake(robot,delays,gamepad_1,gamepad_2);
        robot.setBulkReadManual();
        robot.teleopInit();

        robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.hslides.resetPosition();
    }

    @Override
    public void loop() {
        //TODO: Try-Catch Everything Before Competition

        //Update Functions - Called Once at Start of Every Loop
        robot.update();
        gamepad_1.update();
        gamepad_2.update();
        delays.update();
        intake.update();
        telemetry.update();

        // Arcade Drive
        // The last 3rd and 4th parameters can be tuned to driver's preference.
        // The 3rd parameter changes the minimum the joystick should move in order to count.
        // The 4th parameter changes the angle between the joysticks to create better strafing and combat unwanted strafing.
        // The 5th parameter is the maxPower (from 0 to 1, keep at 1 unless special cases)
        robot.drive.arcadeDrive(gamepad_1, gamepad_1.a.isToggled(), ITDConstants.SLOW_MULT, 0.15f, (float) Math.tan(Math.toRadians(15)), 0.8f);

        //Change alliance colors (for intake)
        if (gamepad_1.start.isToggled()) {robot.setAllianceColor(RobotRevampedITD.AllianceColor.None);}
        else if (gamepad_1.back.isPress()) {AllianceColorInstance.handleAllianceColor(robot);}

        //Extend Hslide
        if (gamepad_1.left_bumper.isPress()) {intake.fullExtend();}

        //Transfer
        if (gamepad_1.right_bumper.isPress()) {intake.transfer();}

        //Intake Goes Down
        if (gamepad_2.b.isPress()) {intake.intakeDown();}

        //Transfer
        if (gamepad_2.y.isPress()) {intake.transfer();}

        //Hslides Finetune Upwards
        if (gamepad_2.left_trigger > 0.15f && robot.hslides.getMode() == DcMotor.RunMode.RUN_TO_POSITION) {intake.extend(intake.hslidePosition + Math.round(gamepad_2.left_trigger * 20));}

        //Hslides Finetune Downwards
        if (gamepad_2.right_trigger > 0.15f && robot.hslides.getMode() == DcMotor.RunMode.RUN_TO_POSITION) {intake.extend(intake.hslidePosition - Math.round(gamepad_2.right_trigger * 20));}

        //Outtake
        if (gamepad_2.left_bumper.isPress()) {robot.intake.setPowerFaster(-0.5f);}
        if (gamepad_2.left_bumper.isReleased()) {robot.intake.setPowerFaster(0f);}

        //Trapdoor
        if (gamepad_2.right_bumper.isTrue() && robot.hslideLock.getPositionFaster() == ITDConstants.HSLIDE_LOCK_UP) {robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_OPEN);}
        if (gamepad_2.right_bumper.isReleased()) {robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED);}

        //Intake
        if (gamepad_2.a.isPress()) {intake.intakeToggle();}


    }

    public void stop() {
        AllianceColorInstance.reset();
        delays.clear();
        robot.close();
    }
}