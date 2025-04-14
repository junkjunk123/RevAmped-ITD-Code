package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.CommandScheduler.Delay;

public class ItsOver {
    if (firstTime2) {
        scheduler.add(new Delay(() -> transferComplete, () -> {
            scheduler.add(new Delay(200, () -> {
                if (robot.hslides.getCurrentState() != hSlideMotor.HslideState.OUT) {
                    robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX / 2, false);
                }

                intakeFourbar.intakePreloadAuto();
            }));

            if (depo) {
                robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                raiseVSlides();
                depositionArm.autoBasketDepo(turretPos, () -> firstTime1 = true);
            }
        }));

        firstTime2 = false;
    }

        if (firstTime) {
        firstTime = false;
        scheduler.delays.addOptionalDelay(!depo, new Delay(() -> firstTime1 && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25, () -> {
            if (depo) {
                dropInBasket();
                scheduler.add(new Delay(450, () -> {
                    robot.vslides.retractAuto(follower);
                    depositionArm.resetDepoArmAuto();
                }));
            }

            if (intake) {
                scheduler.delays.addOptionalDelay(!depo, new Delay(500, () -> {
                    intake(ITDConstants.HSLIDES_MAX);
                    Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() == ITDColor.DetectionColor.Yellow, () -> transfer(action, false, true));
                    colorSensorDelay.setCancelation(2000, () -> scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> transfer(failureAction, false, true))));
                    scheduler.add(colorSensorDelay);
                }));
            }
        }));
    }
}
