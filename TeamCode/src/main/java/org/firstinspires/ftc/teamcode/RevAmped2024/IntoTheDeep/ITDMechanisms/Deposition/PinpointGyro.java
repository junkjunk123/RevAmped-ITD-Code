package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.pedropathing.localization.GoBildaPinpointDriver;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.MathFunctions;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwDevice;
import revAmped.purepursuit.util.Range;

public class PinpointGyro implements HwDevice {
    private String id;
    private double startHeading;
    private double currentHeading;
    private final GoBildaPinpointDriver pinpoint;
    private RobotRevampedITD.AllianceColor alliance;

    public PinpointGyro(HardwareMap hardwareMap, String id, Pose startPose, RobotRevampedITD.AllianceColor alliance) {
        this.id = id;
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        pinpoint.setOffsets(-78, 2.5);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();

        startHeading = startPose.getHeading();
        currentHeading = startHeading;
    }

    @Override
    public String getId() {
        return id;
    }

    @Override
    public void update() {
        pinpoint.update(GoBildaPinpointDriver.readData.ONLY_UPDATE_HEADING);
        currentHeading = startHeading + pinpoint.getHeading();
    }

    public void resetHeading(double heading) {
        startHeading = heading - pinpoint.getHeading();
    }

    public void resetHeading() {
        resetHeading(0);
    }

    public double getHeading() {
        return currentHeading;
    }

    private double findWristPositionBasket(double targetPosition) {
        double currentHeadingNormalized = MathFunctions.normalizeAngle(currentHeading);
        double target = ITDConstants.DEPO_WRIST_RIGHT_DIAGONAL_BASKET + 2 * (targetPosition - currentHeadingNormalized + Math.PI / 4) * (ITDConstants.DEPO_WRIST_LEFT_DIAGONAL_BASKET - ITDConstants.DEPO_WRIST_RIGHT_DIAGONAL_BASKET) / Math.PI;

        if (ITDConstants.DEPO_WRIST_LEFT_DIAGONAL_BASKET >= ITDConstants.DEPO_WRIST_RIGHT_DIAGONAL_BASKET) {
            target = Range.clip(target, ITDConstants.DEPO_WRIST_RIGHT_DIAGONAL_BASKET, ITDConstants.DEPO_WRIST_LEFT_DIAGONAL_BASKET);
            return target;
        } else {
            target = Range.clip(target, ITDConstants.DEPO_WRIST_LEFT_DIAGONAL_BASKET, ITDConstants.DEPO_WRIST_RIGHT_DIAGONAL_BASKET);
            return target;
        }
    }

    public void setAlliance(RobotRevampedITD.AllianceColor alliance) {
        this.alliance = alliance;
    }

    private double findTargetPosition(boolean basket) {
        if (basket) {
            return 7 * Math.PI / 4;
        } else {
            return Math.PI;
        }
    }

    public double findWristPosition(boolean basket) {
        return findWristPositionBasket(findTargetPosition(basket));
    }
}
