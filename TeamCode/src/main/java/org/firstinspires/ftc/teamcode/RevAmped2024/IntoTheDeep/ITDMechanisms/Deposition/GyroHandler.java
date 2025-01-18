package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.pedropathing.pathgen.MathFunctions;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.purepursuit.util.Range;

public class GyroHandler {
    private final PinpointGyro pinpoint;
    private final DepoWristServo wristServo;
    private final DepoTurretServo turretServo;
    private boolean activated = false;
    private double targetHeading = 0;
    private double currentHeading = 0;

    public enum GyroState {
        RUNG,
        BASKET_MIDDLE,
        BASKET_RIGHT, // the one we want to use when heading is at 0 radians
        BASKET_LEFT, // the one we want to use when heading is at 3*PI/4 radians
        SPECIMEN_INTAKE
    }
    private GyroState currentState;

    public GyroHandler(PinpointGyro pinpoint, DepoWristServo wristServo, DepoTurretServo turretServo) {
        this.pinpoint = pinpoint;
        this.wristServo = wristServo;
        this.turretServo = turretServo;
    }

    private double findTargetHeading() {
        if (currentState == GyroState.RUNG) {
            return Math.PI;
        } else {
            return 0;
        }
    }

    public double getTargetHeading() {
        return targetHeading;
    }

    public boolean isActivated() {
        return activated;
    }

    public void start(GyroState gyroState) {
        activated = true;
        currentState = gyroState;
    }

    public void stop() {
        activated = false;
    }

    public void update() {
        if (activated) {
            currentHeading = pinpoint.getHeading();
            if (currentState == GyroState.RUNG) {
                turretServo.setCurrentState(DepoTurretServo.TurretState.GYRO_RUNG, computeIndependentTurretPosition(findTargetHeading()));
            } else if (currentState == GyroState.SPECIMEN_INTAKE) {
                turretServo.setCurrentState(DepoTurretServo.TurretState.GYRO_SPECIMEN_INTAKE, computeIndependentTurretPosition(findTargetHeading()));
            }
        }
    }

    private float computeIndependentTurretPosition(double targetPosition) {
        double currentHeadingNormalized = MathFunctions.normalizeAngle(currentHeading);
        double target = ITDConstants.DEPO_TURRET_RUNG_RIGHT + 2 * (targetPosition - currentHeadingNormalized + Math.PI / 4) * (ITDConstants.DEPO_TURRET_RUNG_LEFT - ITDConstants.DEPO_TURRET_RUNG_RIGHT) / Math.PI;

        if (ITDConstants.DEPO_TURRET_RUNG_LEFT >= ITDConstants.DEPO_TURRET_RUNG_RIGHT) {
            target = Range.clip(target, ITDConstants.DEPO_TURRET_RUNG_RIGHT, ITDConstants.DEPO_TURRET_RUNG_LEFT);
        } else {
            target = Range.clip(target, ITDConstants.DEPO_TURRET_RUNG_LEFT, ITDConstants.DEPO_TURRET_RUNG_RIGHT);
        }

        return (float) target;
    }
}
