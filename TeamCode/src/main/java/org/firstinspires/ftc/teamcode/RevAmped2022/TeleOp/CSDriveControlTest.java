package org.firstinspires.ftc.teamcode.RevAmped2022.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.MathFunctions;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Vector;
import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

import revAmped.components.Button;
import revAmped.components.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "CS Drive Controls Test", group = "Game")
public class CSDriveControlTest extends OpMode{

    private RobotRevAmpedCS robot;
    private Follower follower;

    private Vector driveVector;
    private Vector headingVector;

    boolean slowMode = false;

    private Button SLOW_MODE = new Button();
    double x=0;
    double y=0;
    double rx=0;

    private final float DZ = 0.15f;

    @Override
    public void init() {
        follower = new Follower(hardwareMap, false);

        gamepad1.reset();
        gamepad2.reset();

        robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        robot.drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        driveVector = new Vector();
        headingVector = new Vector();

        for (int i = 0; i < 5; i++) {
            robot.leds[i].off();
            robot.leds[i].draw();
        }
    }

    @Override
    public void loop() {

        long timestamp = System.currentTimeMillis();

        if (gamepad1.right_bumper && SLOW_MODE.canPress(timestamp)) {
            slowMode = !slowMode;
        }

        if (Math.abs(gamepad1.left_stick_y) > DZ) {
            y = -0.5*Math.tan(gamepad1.left_stick_y*1.12); // Remember, this is reversed!
        } else {
            y = 0;
        }

        if (Math.abs(gamepad1.left_stick_x) > DZ) {
            x = 0.5*Math.tan(gamepad1.left_stick_x*1.12);
        } else {
            x = 0;
        }

        if (Math.abs(gamepad1.right_stick_x) > DZ) {
            rx = 0.5*Math.tan(gamepad1.right_stick_x*1.12);
        } else {
            rx = 0;
        }

        driveVector.setOrthogonalComponents(y, -x);
        driveVector.setMagnitude(MathFunctions.clamp(driveVector.getMagnitude(), 0, 1));
        driveVector.rotateVector(follower.getPose().getHeading());

        headingVector.setComponents(-rx, follower.getPose().getHeading());

        follower.setMovementVectors(follower.getCentripetalForceCorrection(), headingVector, driveVector);
        follower.update();

        telemetry.addData("leftRear",robot.driveLeftBack.getPower());
        telemetry.addData("leftFront",robot.driveLeftFront.getPower());
        telemetry.addData("RightRear",robot.driveRightBack.getPower());
        telemetry.addData("RightFront",robot.driveRightFront.getPower());
    }
}
