package revAmped.components.Hardware;

import static org.firstinspires.ftc.teamcode.roadrunner.drive.DriveConstants.RUN_USING_ENCODER;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.roadrunner.purepursuit.geometry.Point;

import java.util.Arrays;
import java.util.List;

import revAmped.components.GamepadDevices.Button;
import revAmped.components.GamepadDevices.RevAmpedGamepad;

public class HwMecanumDrive {
    public final DcMotorEx leftFront, leftRear, rightRear, rightFront;
    private double lf, lr, rr, rf;
    private double prevlf, prevlr, prevrr, prevrf;
    private List<DcMotorEx> motors;

    public HwMecanumDrive(HardwareMap hardwareMap) {
        rightFront = hardwareMap.get(DcMotorEx.class, "motor_rf");
        rightRear = hardwareMap.get(DcMotorEx.class, "motor_rb");
        leftFront = hardwareMap.get(DcMotorEx.class, "motor_lf");
        leftRear = hardwareMap.get(DcMotorEx.class, "motor_lb");

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftRear.setDirection(DcMotorSimple.Direction.REVERSE);

        motors = Arrays.asList(leftFront, leftRear, rightRear, rightFront);

        for (DcMotorEx motor : motors) {
            MotorConfigurationType motorConfigurationType = motor.getMotorType().clone();
            motorConfigurationType.setAchieveableMaxRPMFraction(1.0);
            motor.setMotorType(motorConfigurationType);
        }

        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setPowers(double lf, double lr, double rr, double rf) {
        this.lf = lf;
        this.lr = lr;
        this.rr = rr;
        this.rf = rf;
    }

    public void setStrafePower(float pwrl, float pwrr) {
        lf = pwrl;
        lr = -pwrl;
        rr = pwrr;
        rf = -pwrr;
    }

    public void setPower(double pwrl, double pwrr) {
        setPowers(pwrl, pwrl, pwrr, pwrr);
    }

    public void update() {
        if (rf != prevrf) {
            rightFront.setPower(rf);
            prevrf = rf;
        }

        if (rr != prevrr) {
            rightRear.setPower(rr);
            prevrr = rr;
        }

        if (lf != prevlf) {
            leftFront.setPower(lf);
            prevlf = lf;
        }

        if (lr != prevlr) {
            leftRear.setPower(lr);
            prevlr = lr;
        }
    }

    private Point smoothGamepadAngle(double x, double y, double zeroAngle) {
        if (x == 0 || y==0) {
            return new Point(x,y);
        } else if (Math.abs(y/x) < zeroAngle) {
            return new Point(x, 0);
        } else if (Math.abs(x/y) < zeroAngle) {
            return new Point(0,y);
        } else {
            return new Point(x,y);
        }
    }

    public void arcadeDrive(RevAmpedGamepad gamepad1, boolean slowMode, float slowMult, float DZ, float angleZero, float maxPower) {
        if (Math.abs(gamepad1.left_stick_y) > DZ || Math.abs(gamepad1.left_stick_x) > DZ || Math.abs(gamepad1.right_stick_x) > DZ) {
            double x, y, rx;

            x = gamepad1.left_stick_x;
            y = gamepad1.left_stick_y;
            rx = gamepad1.right_stick_x;


            Point movementVector = smoothGamepadAngle(gamepad1.left_stick_x, gamepad1.left_stick_y, angleZero);

            if (Math.abs(y) > DZ) {
                y = -0.5 * Math.tan(movementVector.y * 1.12); // Remember, this is reversed!
            } else {
                y = 0;
            }

            if (Math.abs(x) > DZ) {
                x = 0.5 * Math.tan(movementVector.x * 1.12);
            } else {
                x = 0;
            }

            if (Math.abs(rx) > DZ) {
                rx = 0.5 * Math.tan(rx * 1.12);
            } else {
                rx = 0;
            }

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            double frontLeftPow = (y + x + rx) / denominator;
            double backLeftPow = (y - x + rx) / denominator;
            double frontRightPow = (y - x - rx) / denominator;
            double backRightPow = (y + x - rx) / denominator;

            setPowers(slowMode ? slowMult * frontLeftPow : frontLeftPow, slowMode ? slowMult * backLeftPow : backLeftPow,
                    slowMode ? slowMult * frontRightPow : frontRightPow, slowMode ? slowMult * backRightPow : backRightPow);
        } else {
            setPowers(0,0,0,0);
        }
    }

    public void tankDrive(Gamepad gamepad1, boolean slowMode, float slowMult, double DZ) {
        float x1 = gamepad1.left_stick_x;
        float y1 = -gamepad1.left_stick_y;
        float x2 = gamepad1.right_stick_x;
        float y2 = -gamepad1.right_stick_y;

        x1 = Button.scaleInput(x1);
        x2 = Button.scaleInput(x2);
        y1 = Button.scaleInput(y1);
        y2 = Button.scaleInput(y2);

        // drive
        if (slowMode == true) {
            x1 = Range.clip(x1 * slowMult, -1f, 1f);
            x2 = Range.clip(x2 * slowMult, -1f, 1f);
            y1 = Range.clip(y1 * slowMult, -1f, 1f);
            y2 = Range.clip(y2 * slowMult, -1f, 1f);
        }

        //strafe
        if ((Math.abs(y1) < Math.abs(x1) && Math.abs(y2) < Math.abs(x2)) || (Math.abs(y1) < Math.abs(x1) && x2 == 0) || (Math.abs(y2) < Math.abs(x2) && x1 == 0)) {
            if (Math.abs(x1) >= DZ || Math.abs(x2) >= DZ) {
                float avg = (x1 + x2) / 2f;
                setStrafePower(avg, avg);
            } else {
                setPower(0,0);
            }
        }

        //straight tank and turning
        else {
            if (Math.abs(y1) >= DZ || Math.abs(y2) >= DZ) {
                setPower(y1, y2);
            } else {
                setPower(0f,0f);
            }
        }
    }

    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior zeroPowerBehavior) {
        for (DcMotorEx motor : motors) {
            motor.setZeroPowerBehavior(zeroPowerBehavior);
        }
    }
}
