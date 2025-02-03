package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.MathFunctions;
import com.pedropathing.pathgen.Point;
import com.pedropathing.pathgen.Vector;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.purepursuit.util.Range;

public class GyroHandler {
    private final PinpointGyro pinpoint;
    private final DepoWristServo wristServo;
    private final DepoTurretServo turretServo;
    private double targetHeading = 0;

    private static Pose BASKET_CENTER_POSE = new Pose(6, 137.75, Math.toRadians(-45));
    private static Pose BASKET_RIGHT_POSE = new Pose(7.5, 140, Math.toRadians(-45));
    private static Pose BASKET_LEFT_POSE = new Pose(4.25,136, Math.toRadians(-45));

    public enum GyroState {
        RUNG_DOWN,
        RUNG_UP,
        BASKET_MIDDLE,
        BASKET_RIGHT, // the one we want to use when heading is at 0 radians
        BASKET_LEFT, // the one we want to use when heading is at 3*PI/4 radians
        SPECIMEN_INTAKE,
        UNACTIVATED
    }
    private GyroState currentState = GyroState.UNACTIVATED;

    public GyroHandler(PinpointGyro pinpoint, DepoWristServo wristServo, DepoTurretServo turretServo) {
        this.pinpoint = pinpoint;
        this.wristServo = wristServo;
        this.turretServo = turretServo;
    }

    public GyroHandler(RobotRevampedITD robot) {
        this(robot.pinpoint, robot.depoWrist, robot.depoTurret);
    }

    private double findTargetHeading() {
        if (currentState == GyroState.RUNG_DOWN) {
            return Math.PI;
        } else {
            return 0;
        }
    }

    public double getTargetHeading() {
        return targetHeading;
    }

    public void start(GyroState gyroState) {
        start(gyroState, true, true);
    }

    public void start(GyroState gyroState, boolean setWristState, boolean setTurretState) {
        currentState = gyroState;

        if (gyroState == GyroState.RUNG_DOWN) {
            if (setTurretState) {
                turretServo.setCurrentState(DepoTurretServo.TurretState.GYRO_RUNG);
            }
            if (setWristState) {
                wristServo.setCurrentState(DepoWristServo.WristState.GYRO_RUNG_DOWN);
            }
        } else if (gyroState == GyroState.BASKET_LEFT || gyroState == GyroState.BASKET_RIGHT || gyroState == GyroState.BASKET_MIDDLE) {
            if (setTurretState) {
                turretServo.setCurrentState(DepoTurretServo.TurretState.GYRO_BASKET);
            }
            if (setWristState) {
                wristServo.setCurrentState(DepoWristServo.WristState.GYRO_BASKET);
            }
        } else if (gyroState == GyroState.SPECIMEN_INTAKE) {
            if (setTurretState) {
                turretServo.setCurrentState(DepoTurretServo.TurretState.GYRO_SPECIMEN_INTAKE);
            }
            if (setWristState) {
                wristServo.setCurrentState(DepoWristServo.WristState.GYRO_SPECIMEN_INTAKE);
            }
        } else if (gyroState == GyroState.RUNG_UP) {
            if (setTurretState) {
                turretServo.setCurrentState(DepoTurretServo.TurretState.GYRO_RUNG);
            }
            if (setWristState) {
                wristServo.setCurrentState(DepoWristServo.WristState.GYRO_RUNG_UP);
            }
        }
    }

    public void stop() {
        currentState = GyroState.UNACTIVATED;
    }

    public void update() {
        if (!(wristServo.getCurrentState() == DepoWristServo.WristState.GYRO_RUNG_DOWN || wristServo.getCurrentState() == DepoWristServo.WristState.GYRO_BASKET || wristServo.getCurrentState() == DepoWristServo.WristState.GYRO_SPECIMEN_INTAKE)
            && !(turretServo.getCurrentState() == DepoTurretServo.TurretState.GYRO_BASKET || turretServo.getCurrentState() == DepoTurretServo.TurretState.GYRO_SPECIMEN_INTAKE || turretServo.getCurrentState() == DepoTurretServo.TurretState.GYRO_RUNG)) {
            currentState = GyroState.UNACTIVATED;
        } else if (currentState != GyroState.UNACTIVATED){
            if (currentState == GyroState.BASKET_MIDDLE) {
                updateBasket(BASKET_CENTER_POSE);
            } else if (currentState == GyroState.BASKET_LEFT) {
                updateBasket(BASKET_LEFT_POSE);
            } else if (currentState == GyroState.BASKET_RIGHT) {
                updateBasket(BASKET_RIGHT_POSE);
            } else if (currentState == GyroState.RUNG_DOWN || currentState == GyroState.RUNG_UP) {
                updateRung();
            } else if (currentState == GyroState.SPECIMEN_INTAKE) {
                updateSpecimenIntake();
            }
        }
    }

    private float angleToServoPos(double targetPosition, float right, float left) {
        double target = right + 2 * (targetPosition + Math.PI / 4) * (left - right) / Math.PI;

        if (left >= right) {
            target = Range.clip(target, right, left);
        } else {
            target = Range.clip(target, left, right);
        }

        return (float) target;
    }

    private double findAngleToTarget(double current, double target) {
        return target - current;
    }

    private Vector vectorThroughPoints(Point tail, Point head) {
        Vector returnVector = new Vector();
        Point resultant = MathFunctions.subtractPoints(head, tail);
        returnVector.setOrthogonalComponents(resultant.getX(), resultant.getY());
        return returnVector;
    }

    private void updateBasket(Pose targetPose) {
        Vector turretVector = vectorThroughPoints(new Point(pinpoint.getPose()), new Point(targetPose));
        turretServo.setCurrentState(DepoTurretServo.TurretState.GYRO_BASKET, angleToServoPos(getNormalizedAngle(turretVector), ITDConstants.DEPO_TURRET_BASKET_RIGHT, ITDConstants.DEPO_TURRET_BASKET_LEFT));
        wristServo.setCurrentState(DepoWristServo.WristState.GYRO_BASKET, angleToServoPos(findAngleToTarget(7*Math.PI/4, pinpoint.getHeading() + getNormalizedAngle(turretVector)), ITDConstants.DEPO_WRIST_RIGHT_DIAGONAL_BASKET, ITDConstants.DEPO_WRIST_LEFT_DIAGONAL_BASKET));
    }

    private void updateRung() {
        turretServo.setCurrentState(DepoTurretServo.TurretState.GYRO_RUNG, angleToServoPos(findAngleToTarget(pinpoint.getHeading(), 0), ITDConstants.DEPO_TURRET_RUNG_RIGHT, ITDConstants.DEPO_TURRET_RUNG_LEFT));
    }

    private void updateSpecimenIntake() {
        turretServo.setCurrentState(DepoTurretServo.TurretState.GYRO_SPECIMEN_INTAKE, angleToServoPos(findAngleToTarget(pinpoint.getHeading(), Math.PI), ITDConstants.DEPO_TURRET_SPECIMENINTAKE_RIGHT, ITDConstants.DEPO_TURRET_SPECIMENINTAKE_LEFT));
    }

    public GyroState getCurrentState() {
        return currentState;
    }

    public void toggleUpAndDownRung() {
        if (currentState == GyroState.RUNG_DOWN) {
            start(GyroState.RUNG_UP);
        } else if (currentState == GyroState.RUNG_UP) {
            start(GyroState.RUNG_DOWN);
        }
    }

    private double getNormalizedAngle(Vector vector) {
        return Math.atan2(Math.sin(vector.getTheta()), Math.cos(vector.getTheta()));
    }
}
