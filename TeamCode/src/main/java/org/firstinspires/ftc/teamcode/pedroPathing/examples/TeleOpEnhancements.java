package org.firstinspires.ftc.teamcode.pedroPathing.examples;

import static org.firstinspires.ftc.teamcode.pedroPathing.tuning.FollowerConstants.leftFrontMotorName;
import static org.firstinspires.ftc.teamcode.pedroPathing.tuning.FollowerConstants.leftRearMotorName;
import static org.firstinspires.ftc.teamcode.pedroPathing.tuning.FollowerConstants.rightFrontMotorName;
import static org.firstinspires.ftc.teamcode.pedroPathing.tuning.FollowerConstants.rightRearMotorName;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.components.RevAmpedGamepad;

/**
 * This is the TeleOpEnhancements OpMode. It is an example usage of the TeleOp enhancements that
 * Pedro Pathing is capable of.
 *
 * @author Anyi Lin - 10158 Scott's Bots
 * @author Aaron Yang - 10158 Scott's Bots
 * @author Harrison Womack - 10158 Scott's Bots
 * @version 1.0, 3/21/2024
 */
@TeleOp(name = "Pedro Pathing TeleOp Enhancements", group = "Test")
@Disabled
public class TeleOpEnhancements extends OpMode {
    private Follower follower;

    private DcMotorEx leftFront;
    private DcMotorEx leftRear;
    private DcMotorEx rightFront;
    private DcMotorEx rightRear;

    private Boolean slowMode = false;

    private Boolean useCentripetal = true;

    private SampleMecanumDrive drive;

    private double slowMult;

//    private RobotRevAmpedCS robot;

    private RevAmpedGamepad gamepad_1;

    /**
     * This initializes the drive motors as well as the Follower and motion Vectors.
     */
    @Override
    public void init() {
        follower = new Follower(hardwareMap);

        leftFront = hardwareMap.get(DcMotorEx.class, leftFrontMotorName);
        leftRear = hardwareMap.get(DcMotorEx.class, leftRearMotorName);
        rightRear = hardwareMap.get(DcMotorEx.class, rightRearMotorName);
        rightFront = hardwareMap.get(DcMotorEx.class, rightFrontMotorName);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        follower.startTeleopDrive();

        if (gamepad1.a) {
            slowMode = !slowMode;
        }

        drive = new SampleMecanumDrive(hardwareMap);
//        robot = new RobotRevAmpedCS(this);

//        robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        gamepad_1 = new RevAmpedGamepad(gamepad1);
    }

    /**
     * This runs the OpMode. This is only drive control with Pedro Pathing live centripetal force
     * correction.
     */
    @Override
    public void loop() {
        if (useCentripetal) {
            follower.setTeleOpMovementVectors(RevAmpedGamepad.smoothControls(-gamepad1.left_stick_y), RevAmpedGamepad.smoothControls(-gamepad1.left_stick_x), RevAmpedGamepad.smoothControls(-gamepad1.right_stick_x));
            follower.update();
        } else {
            drive.arcadeDrive(gamepad1, slowMode, 0.15);
        }

        if (gamepad_1.y.isToggled()) {
            useCentripetal = !useCentripetal;
        }

        if (gamepad_1.a.isToggled()) {
            slowMode = !slowMode;
        }

        if (slowMode) {
            slowMult = 0.5;
        } else {
            slowMult = 1;
        }

        telemetry.addData("useCentripetal",useCentripetal);
        telemetry.addData("slowMode",slowMode);

        gamepad_1.update();
    }
}
