package revAmped.purepursuit;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

import revAmped.components.Drive.Drive;

public class PidMoveFunction {

    //-----------------------------------------------------------------------
    //constants
    //PID Constants
    private final float kPT = 0.030f, kIT = 0.03f, kDT = 0.0016f;
//    private final float kP = 0.024f, kI = 0.012f, kD = 0.003f;
//    private final float kPT = 0.018f, kIT = 0.002f, kDT = 0.0016f;
    //same as pidTurn in StateAuto
//    private float kPT = 0.045f;
//    private float kIT = 0.02f;
//    private float kDT = 0.005f;
    //tested on 5/9/2021
    private final float kP = 0.09f, kI = 0.012f, kD = 0.00016f;
    //THRESHOLDS FOR ACCURACY
//    private final float H_THRES = 1f;
//    private final float D_THRES = 0.75f;


    private final float H_THRES = 0.3f;
    private final float D_THRES = 0.3f;
//    private final float H_THRES = 6f;
//    private final float D_THRES = 5f;

    private final float MAX_I = 0.09f;
    private final float MAX_IH = 0.02f;
    private final float MAX_D = 0.2f;
    private final float MAX_DH = 0.1f;

    //calculate x, y, heading
    private double x = 0, y = 0, heading = 0;
    //error variables
    private float errorX = 0, errorY = 0, error = 0;
    private float xRawError = 0, yRawError = 0;
    //p, i , d terms
    private float p = 0, i = 0, d = 0, pid = 0;
    private float pH = 0, iH = 0, dH = 0, pidH = 0;
    //i and d term variables
    private float currentErrorX = 0, currentErrorY = 0, currentError, tChange = 0, pastTIme = 0;
    private float pastD = 0;

    private float headingDeg = 0, hError = 0, pastHError = 0, hErrorSum = 0;
    private float maxHPower = (float) (0.7f);

    //CALCULATIONS for power vectors
    private float sF;

    public void resetValues(){
        this.currentErrorX = 0;
        this.currentErrorY = 0;
        this.currentError = 0;
        this.tChange = 0;
        this.pastTIme =0;
        this.headingDeg = 0;
        this.hError = 0;
        this.pastHError = 0;
        this.hErrorSum = 0;
        this.maxHPower = (float) (0.5f * 0.7);
        this.p = 0;
        this.i = 0;
        this.d = 0;
        this.pid = 0;
        this.pH = 0;
        this.iH = 0;
        this.dH = 0;
        this.pidH = 0;
        this.errorX = 0;
        this.errorY = 0;
        this.error = 0;
        this.xRawError = 0;
        this.yRawError = 0;
        this.x = 0;
        this.y = 0;
        this.heading = 0;
        this.sF =0;
    }

    /**
     * preliminary move to point function
     * @throws InterruptedException
     */
    public boolean pidMoveToPoint(
            float xGoal,
            float yGoal,
            float hGoal,
            float power,
            double worldXPosition, double worldYPosition, double worldAngle_rad, Drive drive
    ){
        ElapsedTime tElapsed = new ElapsedTime();
        x = worldXPosition;
        y = worldYPosition;
        heading = worldAngle_rad;
        //raw error values
        xRawError = (float) (xGoal - x);
        yRawError = (float) (yGoal - y);
        //apply rotation matrix to find error in reference to robot
        errorX = (float) (Math.cos(-heading) * xRawError - Math.sin(-heading) * yRawError);
        errorY = (float) (Math.sin(-heading) * xRawError + Math.cos(-heading) * yRawError);
        error = (float) Math.sqrt(Math.pow(errorX, 2) + Math.pow(errorY, 2));

        if (!(Math.abs(errorX) < D_THRES && Math.abs(errorY) < D_THRES)) {
            //calculate proportional term
            p = error * kP;
            //calculate integral term
            tChange = (float) (tElapsed.time() - pastTIme);
            currentErrorX += errorX * tChange;
            currentErrorY += errorY * tChange;
            currentError = (float) Math.sqrt(Math.pow(currentErrorX, 2) + Math.pow(currentErrorY, 2));
            i = currentError * kI;
            if (Math.signum(i) == 1) {
                i = Math.min(i, MAX_I);
            } else {
                i = Math.max(i, -MAX_I);
            }
            //calculate derivative term
            d = (kD * (error - pastD) / tChange);
            if (Math.signum(d) == 1) {
                d = Math.min(d, MAX_D);
            } else {
                d = Math.max(d, -MAX_D);
            }
            pastD = error;
            //calculate pid power for driving
            pid = Range.clip(p + i + d, -power, power);
        } else {
            pid = 0;
            //driveDone = true;
        }
        //Calculate p heading term
        //Calculate heading error, if too much then set error to same as previous error
        headingDeg = (float) Math.toDegrees(worldAngle_rad);
        hError = (float) AngleWrap((headingDeg - hGoal));
        //low heading error, reduce max turn power
        if (Math.abs(hError) < 10) {
            maxHPower = 0.3f;
        }

        if (!(Math.abs(hError) < H_THRES)) {
            //calculate p term
            pH = hError * kPT;
            //calculate i term
            hErrorSum += hError * tChange;
            iH = hErrorSum * kIT;
            if (Math.signum(iH) == 1) {
                iH = Math.min(iH, MAX_IH);
            } else {
                iH = Math.max(iH, -MAX_IH);
            }
            //calculate d term
            dH = (kDT * (hError - pastHError) / tChange);
            if (Math.signum(dH) == 1) {
                dH = Math.min(dH, MAX_DH);
            } else {
                dH = Math.max(dH, -MAX_DH);
            }
            pastHError = hError;
            //calculate total heading power
            pidH = Range.clip(pH + iH + dH, -maxHPower, maxHPower);
        } else {
            pidH = 0;
        }
        //scale the powers
        float powerSum = Math.abs(pidH) + Math.abs(pid);

        if (powerSum > 1) {
            pid /= powerSum;
            pidH /= powerSum;
        }

        //if error is less than threshold, the final position has been reached
        if (Math.abs(hError) < H_THRES && Math.abs(errorX) < D_THRES && Math.abs(errorY) < D_THRES) {
            drive.stop();
            RobotLog.v("Reached Goal ----------------------------------------");
            return true;
        }
        //updating calculations
        if (Math.signum(errorY / errorX) == 1) {
            sF = (float) Math.tan((Math.PI / 4) - Math.atan(errorX / errorY));
        } else {
            sF = (float) Math.tan((Math.PI / 4) + Math.atan(errorX / errorY));
        }
        RobotLog.vv("Values", " kP=%f, kI=%f, kD=%f ", kP,kI,kD);
        RobotLog.vv("Values", " herror=%f, worldAngle_rad=%f, toDegrees=%f,  hgoal=%f", hError, worldAngle_rad, Math.toDegrees(worldAngle_rad), hGoal);
        RobotLog.vv("Values", "xpositon=%f, yposition=%f, xgoal=%f, ygoal=%f, errorX=%f, error_y=%f,error=%f, ", worldXPosition, worldYPosition, xGoal, yGoal, errorX, errorY, error);

        //movement
        if (Math.signum(errorX) != Math.signum(errorY)) {
            if (errorY < 0) {//y < 0, x > 0
                drive.driveLeftFront.setPower(sF * -pid + pidH);
                drive.driveLeftBack.setPower(-pid + pidH);
                drive.driveRightFront.setPower(pid + pidH);
                drive.driveRightBack.setPower(sF * pid + pidH);
            } else if (errorY >= 0 && errorX < 0) {//y > 0, x < 0
                drive.driveLeftFront.setPower(sF * pid + pidH);
                drive.driveLeftBack.setPower(pid + pidH);
                drive.driveRightFront.setPower(-pid + pidH);
                drive.driveRightBack.setPower(sF * -pid + pidH);
            }
        } else {
            if (errorY < 0) {//y < 0, x < 0
                drive.driveLeftFront.setPower(-pid + pidH);
                drive.driveLeftBack.setPower(sF * -pid + pidH);
                drive.driveRightFront.setPower(sF * pid + pidH);
                drive.driveRightBack.setPower(pid + pidH);
            } else {//y > 0, x > 0
                drive.driveLeftFront.setPower(pid + pidH);
                drive.driveLeftBack.setPower(sF * pid + pidH);
                drive.driveRightFront.setPower(sF * -pid + pidH);
                drive.driveRightBack.setPower(-pid + pidH);
            }
        }
        pastTIme = tChange;
        return false;
    }

    public boolean pidMoveToPoint(
            float xGoal,
            float yGoal,
            float hGoal,
            float power,
            double worldXPosition, double worldYPosition, double worldAngle_rad, SampleMecanumDrive drive
    ){
        ElapsedTime tElapsed = new ElapsedTime();
        x = worldXPosition;
        y = worldYPosition;
        heading = worldAngle_rad;
        //raw error values
        xRawError = (float) (xGoal - x);
        yRawError = (float) (yGoal - y);
        //apply rotation matrix to find error in reference to robot
        errorX = (float) (Math.cos(-heading) * xRawError - Math.sin(-heading) * yRawError);
        errorY = (float) (Math.sin(-heading) * xRawError + Math.cos(-heading) * yRawError);
        error = (float) Math.sqrt(Math.pow(errorX, 2) + Math.pow(errorY, 2));

        if (!(Math.abs(errorX) < D_THRES && Math.abs(errorY) < D_THRES)) {
            //calculate proportional term
            p = error * kP;
            //calculate integral term
            tChange = (float) (tElapsed.time() - pastTIme);
            currentErrorX += errorX * tChange;
            currentErrorY += errorY * tChange;
            currentError = (float) Math.sqrt(Math.pow(currentErrorX, 2) + Math.pow(currentErrorY, 2));
            i = currentError * kI;
            if (Math.signum(i) == 1) {
                i = Math.min(i, MAX_I);
            } else {
                i = Math.max(i, -MAX_I);
            }
            //calculate derivative term
            d = (kD * (error - pastD) / tChange);
            if (Math.signum(d) == 1) {
                d = Math.min(d, MAX_D);
            } else {
                d = Math.max(d, -MAX_D);
            }
            pastD = error;
            //calculate pid power for driving
            pid = Range.clip(p + i + d, -power, power);
        } else {
            pid = 0;
            //driveDone = true;
        }
        //Calculate p heading term
        //Calculate heading error, if too much then set error to same as previous error
        headingDeg = (float) Math.toDegrees(worldAngle_rad);
        hError = (float) AngleWrap((headingDeg - hGoal));
        //low heading error, reduce max turn power
        if (Math.abs(hError) < 10) {
            maxHPower = 0.3f;
        }

        if (!(Math.abs(hError) < H_THRES)) {
            //calculate p term
            pH = hError * kPT;
            //calculate i term
            hErrorSum += hError * tChange;
            iH = hErrorSum * kIT;
            if (Math.signum(iH) == 1) {
                iH = Math.min(iH, MAX_IH);
            } else {
                iH = Math.max(iH, -MAX_IH);
            }
            //calculate d term
            dH = (kDT * (hError - pastHError) / tChange);
            if (Math.signum(dH) == 1) {
                dH = Math.min(dH, MAX_DH);
            } else {
                dH = Math.max(dH, -MAX_DH);
            }
            pastHError = hError;
            //calculate total heading power
            pidH = Range.clip(pH + iH + dH, -maxHPower, maxHPower);
        } else {
            pidH = 0;
        }
        //scale the powers
        float powerSum = Math.abs(pidH) + Math.abs(pid);

        if (powerSum > 1) {
            pid /= powerSum;
            pidH /= powerSum;
        }

        //if error is less than threshold, the final position has been reached
        if (Math.abs(hError) < H_THRES && Math.abs(errorX) < D_THRES && Math.abs(errorY) < D_THRES) {
            drive.setMotorPowers(0, 0, 0, 0);
            RobotLog.v("Reached Goal ----------------------------------------");
            return true;
        }
        //updating calculations
        if (Math.signum(errorY / errorX) == 1) {
            sF = (float) Math.tan((Math.PI / 4) - Math.atan(errorX / errorY));
        } else {
            sF = (float) Math.tan((Math.PI / 4) + Math.atan(errorX / errorY));
        }
        RobotLog.vv("Values", " kP=%f, kI=%f, kD=%f ", kP,kI,kD);
        RobotLog.vv("Values", " herror=%f, worldAngle_rad=%f, toDegrees=%f,  hgoal=%f", hError, worldAngle_rad, Math.toDegrees(worldAngle_rad), hGoal);
        RobotLog.vv("Values", "xpositon=%f, yposition=%f, xgoal=%f, ygoal=%f, errorX=%f, error_y=%f,error=%f, ", worldXPosition, worldYPosition, xGoal, yGoal, errorX, errorY, error);

        //movement
        if (Math.signum(errorX) != Math.signum(errorY)) {
            if (errorY < 0) {//y < 0, x > 0
                drive.setMotorPowers(sF * -pid + pidH, -pid + pidH, sF * pid + pidH, pid + pidH);
            } else if (errorY >= 0 && errorX < 0) {//y > 0, x < 0
                drive.setMotorPowers(sF * pid + pidH, pid + pidH, sF * -pid + pidH, -pid + pidH);
            }
        } else {
            if (errorY < 0) {//y < 0, x < 0
                drive.setMotorPowers(-pid + pidH, sF * -pid + pidH, pid + pidH, sF * pid + pidH);
            } else {//y > 0, x > 0
                drive.setMotorPowers(pid + pidH, sF * pid + pidH, -pid + pidH, sF * -pid + pidH);
            }
        }
        pastTIme = tChange;
        return false;
    }

    public static double AngleWrap(double angle){
        while(angle < -180){
            angle += 2 * 180;
        }
        while(angle > 180){
            angle -= 2 * 180;
        }
        return angle;
    }

}
