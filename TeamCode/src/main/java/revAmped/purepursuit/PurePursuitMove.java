package revAmped.purepursuit;

import static revAmped.purepursuit.PidMoveFunction.AngleWrap;

import com.acmerobotics.roadrunner.geometry.Pose2d;

import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

public class PurePursuitMove {
    public void driveInDirectionToPoint (Pose2d currentPos, double driveangle, Pose2d targetPos, SampleMecanumDrive drive, double searchRadius, double headingThreshold) {
        double theta = currentPos.getHeading() - driveangle;
        float sin, cos, max;
        double turn = AngleWrap(targetPos.getHeading() - currentPos.getHeading());
        double leftfront, leftrear, rightfront, rightrear;

        while (Math.sqrt(Math.pow(drive.getPoseEstimate().getX()-targetPos.getX(),2)+Math.pow(drive.getPoseEstimate().getY()-targetPos.getY(),2)) < searchRadius) {
            sin = (float) Math.sin(theta - Math.PI/4);
            cos = (float) Math.cos(theta - Math.PI/4);
            max = Math.max(Math.abs(sin),Math.abs(cos));

            if (turn > 0) {
                leftfront = cos / max + turn;
                leftrear = sin / max + turn;
                rightfront = sin / max - turn;
                rightrear = sin / max - turn;

                leftfront /= 1+Math.abs(turn);
                leftrear /= 1+Math.abs(turn);
                rightfront /= 1+Math.abs(turn);
                rightrear /= 1+Math.abs(turn);

                drive.setPowers(leftfront,leftrear,rightfront,rightrear);
            } else {
                leftfront = cos / max - turn;
                leftrear = sin / max - turn;
                rightfront = sin / max + turn;
                rightrear = sin / max + turn;

                leftfront /= 1+Math.abs(turn);
                leftrear /= 1+Math.abs(turn);
                rightfront /= 1+Math.abs(turn);
                rightrear /= 1+Math.abs(turn);

                drive.setPowers(leftfront,leftrear,rightfront,rightrear);
            }
        }

        while (Math.abs(targetPos.getHeading() - drive.getPoseEstimate().getHeading()) < headingThreshold) {
            if (theta > 0) {
                drive.setPowers(-1,-1,1,1);
            } else {
                drive.setPowers(1,1,-1,-1);
            }
        }

        drive.setPowers(0,0,0,0);
    }

    public void driveToPoint (Pose2d currentPos, Pose2d targetPos, SampleMecanumDrive drive, double searchRadius, double headingThreshold) {

        double deltaX = targetPos.getX() - currentPos.getX();
        double deltaY = targetPos.getY() - currentPos.getY();

        double driveangle = Math.atan2(deltaY,deltaX);

        driveInDirectionToPoint(currentPos, driveangle, targetPos, drive, searchRadius, headingThreshold);
    }


}
