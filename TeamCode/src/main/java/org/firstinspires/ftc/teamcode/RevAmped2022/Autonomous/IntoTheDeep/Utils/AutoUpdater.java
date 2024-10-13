package org.firstinspires.ftc.teamcode.RevAmped2022.Autonomous.IntoTheDeep.Utils;

import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;

import revAmped.components.ITDMechanisms.RobotRevampedITD;

public class AutoUpdater {
    private RobotRevampedITD robot;
    private Follower follower;
    private final boolean isRed;
    private final String scoring;
    private final boolean startNearBasket;

    public enum AutoState {
        SPECIMEN_SCORE,
        FIRST_SAMPLE_INTAKE,
        FIRST_SAMPLE_DEPO,
        SECOND_SAMPLE_INTAKE,
        SECOND_SAMPLE_DEPO,
        THIRD_SAMPLE_INTAKE,
        THIRD_SAMPLE_DEPO,
        SUBMERSIBLE_CYCLE_INTAKE_WITHOUT_WEBCAM,
        SUBMERSIBLE_CYCLE_INTAKE_WITH_WEBCAM,
        SUBMERSIBLE_CYCLE_DEPO,
        PARK;
    }

    public AutoUpdater(RobotRevampedITD robot, Follower follower, boolean isRed, boolean startNearBasket, String scoring) {
        this.follower = follower;
        this.robot = robot;
        this.isRed = isRed;
        this.startNearBasket = startNearBasket;
        this.scoring = scoring;
    }

    public void update(AutoState state) {
        follower.update();
    }

    public void intakeFromSubmersible(boolean useWebcam) {

    }
    public void depoBasket() {}
    public void depoSpecimen() {}
    public void intakePresetSample() {}

    public void specimenScoreRed(boolean intake, boolean useWebcam) {
        if (startNearBasket) {
            follower.followPath(ITDCoordinates.PATH_RED_BASKET_SIDE_SCORE_SPECIMEN, true);
        } else {
            follower.followPath(ITDCoordinates.PATH_RED_FAR_SIDE_SCORE_SPECIMEN, true);
        }

        if (!follower.isBusy()) {
            depoSpecimen();
            if (intake) {
                intakeFromSubmersible(useWebcam);
            }
        }
    }

    public void specimenScoreBlue(boolean intake, boolean useWebcam) {
        if (startNearBasket) {
            follower.followPath(ITDCoordinates.PATH_BLUE_BASKET_SIDE_SCORE_SPECIMEN, true);
        } else {
            follower.followPath(ITDCoordinates.PATH_BLUE_FAR_SIDE_SCORE_SPECIMEN, true);
        }

        if (!follower.isBusy()) {
            depoSpecimen();
            if (intake) {
                intakeFromSubmersible(useWebcam);
            }
        }
    }

    public void submersibleDepoRed() {
        if (scoring == "Parallel") {
            follower.followPath(ITDCoordinates.PATH_RED_BASKET_PARALLEL_SCORE, true);
        } else if (scoring == "Perpendicular") {
            follower.followPath(ITDCoordinates.PATH_RED_BASKET_PERPENDICULAR_SCORE, true);
        } else if (scoring == "Diagonal") {
            follower.followPath(ITDCoordinates.PATH_RED_BASKET_DIAGONAL_SCORE, true);
        }

        if (!follower.isBusy()) {
            depoBasket();
        }
    }

    public void submersibleDepoBlue() {
        if (scoring == "Parallel") {
            follower.followPath(ITDCoordinates.PATH_BLUE_BASKET_PARALLEL_SCORE, true);
        } else if (scoring == "Perpendicular") {
            follower.followPath(ITDCoordinates.PATH_BLUE_BASKET_PERPENDICULAR_SCORE, true);
        } else if (scoring == "Diagonal") {
            follower.followPath(ITDCoordinates.PATH_BLUE_BASKET_DIAGONAL_SCORE, true);
        }

        if (!follower.isBusy()) {
            depoBasket();
        }
    }

    public void depoFirstSampleRed() {
        if (scoring == "Parallel") {
            follower.followPath(ITDCoordinates.PATH_RED_BASKET_SAMPLE1_PARALLEL_DEPOSIT, true);
        } else if (scoring == "Perpendicular") {
            follower.followPath(ITDCoordinates.PATH_RED_BASKET_SAMPLE1_PERPENDICULAR_DEPOSIT, true);
        } else if (scoring == "Diagonal") {
            follower.followPath(ITDCoordinates.PATH_RED_BASKET_SAMPLE1_DIAGONAL_DEPOSIT, true);
        }

        if (!follower.isBusy()) {
            depoBasket();
        }
    }

    public void depoFirstSampleBlue() {
        if (scoring == "Parallel") {
            follower.followPath(ITDCoordinates.PATH_BLUE_BASKET_SAMPLE1_PARALLEL_DEPOSIT, true);
        } else if (scoring == "Perpendicular") {
            follower.followPath(ITDCoordinates.PATH_BLUE_BASKET_SAMPLE1_PERPENDICULAR_DEPOSIT, true);
        } else if (scoring == "Diagonal") {
            follower.followPath(ITDCoordinates.PATH_BLUE_BASKET_SAMPLE1_DIAGONAL_DEPOSIT, true);
        }

        if (!follower.isBusy()) {
            depoBasket();
        }
    }

    public void depoSecondSampleRed() {
        if (scoring == "Parallel") {
            follower.followPath(ITDCoordinates.PATH_RED_BASKET_SAMPLE2_PARALLEL_DEPOSIT, true);
        } else if (scoring == "Perpendicular") {
            follower.followPath(ITDCoordinates.PATH_RED_BASKET_SAMPLE2_PERPENDICULAR_DEPOSIT, true);
        } else if (scoring == "Diagonal") {
            follower.followPath(ITDCoordinates.PATH_RED_BASKET_SAMPLE2_DIAGONAL_DEPOSIT, true);
        }

        if (!follower.isBusy()) {
            depoBasket();
        }
    }

    public void depoSecondSampleBlue() {
        if (scoring == "Parallel") {
            follower.followPath(ITDCoordinates.PATH_BLUE_BASKET_SAMPLE2_PARALLEL_DEPOSIT, true);
        } else if (scoring == "Perpendicular") {
            follower.followPath(ITDCoordinates.PATH_BLUE_BASKET_SAMPLE2_PERPENDICULAR_DEPOSIT, true);
        } else if (scoring == "Diagonal") {
            follower.followPath(ITDCoordinates.PATH_BLUE_BASKET_SAMPLE2_DIAGONAL_DEPOSIT, true);
        }

        if (!follower.isBusy()) {
            depoBasket();
        }
    }

    public void depoThirdSampleRed() {
        if (scoring == "Parallel") {
            follower.followPath(ITDCoordinates.PATH_RED_BASKET_SAMPLE3_PARALLEL_DEPOSIT, true);
        } else if (scoring == "Perpendicular") {
            follower.followPath(ITDCoordinates.PATH_RED_BASKET_SAMPLE3_PERPENDICULAR_DEPOSIT, true);
        } else if (scoring == "Diagonal") {
            follower.followPath(ITDCoordinates.PATH_RED_BASKET_SAMPLE3_DIAGONAL_DEPOSIT, true);
        }

        if (!follower.isBusy()) {
            depoBasket();
        }
    }

    public void depoThirdSampleBlue() {
        if (scoring == "Parallel") {
            follower.followPath(ITDCoordinates.PATH_BLUE_BASKET_SAMPLE3_PARALLEL_DEPOSIT, true);
        } else if (scoring == "Perpendicular") {
            follower.followPath(ITDCoordinates.PATH_BLUE_BASKET_SAMPLE3_PERPENDICULAR_DEPOSIT, true);
        } else if (scoring == "Diagonal") {
            follower.followPath(ITDCoordinates.PATH_BLUE_BASKET_SAMPLE3_DIAGONAL_DEPOSIT, true);
        }

        if (!follower.isBusy()) {
            depoBasket();
        }
    }

    public void intakeFirstSampleRed() {
        if (scoring == "Parallel") {
            follower.followPath(ITDCoordinates.PATH_INTAKE_RED_BLOCK_1_FROM_PARALLEL_DEPO, true);
        } else if (scoring == "Perpendicular") {
            follower.followPath(ITDCoordinates.PATH_INTAKE_RED_BLOCK_1_FROM_PERPENDICULAR_DEPO, true);
        } else if (scoring == "Diagonal") {
            follower.followPath(ITDCoordinates.PATH_INTAKE_RED_BLOCK_1_FROM_DIAGONAL_DEPO, true);
        }
        if (!follower.isBusy()) {
            intakePresetSample();
        }
    }

    public void intakeFirstSampleBlue() {
        if (scoring == "Parallel") {
            follower.followPath(ITDCoordinates.PATH_INTAKE_BLUE_BLOCK_1_FROM_PARALLEL_DEPO, true);
        } else if (scoring == "Perpendicular") {
            follower.followPath(ITDCoordinates.PATH_INTAKE_BLUE_BLOCK_1_FROM_PERPENDICULAR_DEPO, true);
        } else if (scoring == "Diagonal") {
            follower.followPath(ITDCoordinates.PATH_INTAKE_BLUE_BLOCK_1_FROM_DIAGONAL_DEPO, true);
        }
        if (!follower.isBusy()) {
            intakePresetSample();
        }
    }

    public void intakeSecondSampleRed() {
        if (scoring == "Parallel") {
            follower.followPath(ITDCoordinates.PATH_INTAKE_RED_BLOCK_2_FROM_PARALLEL_DEPO, true);
        } else if (scoring == "Perpendicular") {
            follower.followPath(ITDCoordinates.PATH_INTAKE_RED_BLOCK_2_FROM_PERPENDICULAR_DEPO, true);
        } else if (scoring == "Diagonal") {
            follower.followPath(ITDCoordinates.PATH_INTAKE_RED_BLOCK_2_FROM_DIAGONAL_DEPO, true);
        }
        if (!follower.isBusy()) {
            intakePresetSample();
        }
    }

    public void intakeSecondSampleBlue() {
        if (scoring == "Parallel") {
            follower.followPath(ITDCoordinates.PATH_INTAKE_BLUE_BLOCK_2_FROM_PARALLEL_DEPO, true);
        } else if (scoring == "Perpendicular") {
            follower.followPath(ITDCoordinates.PATH_INTAKE_BLUE_BLOCK_2_FROM_PERPENDICULAR_DEPO, true);
        } else if (scoring == "Diagonal") {
            follower.followPath(ITDCoordinates.PATH_INTAKE_BLUE_BLOCK_2_FROM_DIAGONAL_DEPO, true);
        }
        if (!follower.isBusy()) {
            intakePresetSample();
        }
    }

    public void intakeThirdSampleRed() {
        if (scoring == "Parallel") {
            follower.followPath(ITDCoordinates.PATH_INTAKE_RED_BLOCK_3_FROM_PARALLEL_DEPO, true);
        } else if (scoring == "Perpendicular") {
            follower.followPath(ITDCoordinates.PATH_INTAKE_RED_BLOCK_3_FROM_PERPENDICULAR_DEPO, true);
        } else if (scoring == "Diagonal") {
            follower.followPath(ITDCoordinates.PATH_INTAKE_RED_BLOCK_3_FROM_DIAGONAL_DEPO, true);
        }
        if (!follower.isBusy()) {
            intakePresetSample();
        }
    }

    public void intakeThirdSampleBlue() {
        if (scoring == "Parallel") {
            follower.followPath(ITDCoordinates.PATH_INTAKE_BLUE_BLOCK_3_FROM_PARALLEL_DEPO, true);
        } else if (scoring == "Perpendicular") {
            follower.followPath(ITDCoordinates.PATH_INTAKE_BLUE_BLOCK_3_FROM_PERPENDICULAR_DEPO, true);
        } else if (scoring == "Diagonal") {
            follower.followPath(ITDCoordinates.PATH_INTAKE_BLUE_BLOCK_3_FROM_DIAGONAL_DEPO, true);
        }
        if (!follower.isBusy()) {
            intakePresetSample();
        }
    }

    public void intakeFromSubmersibleRed(boolean useWebcam) {
        if (startNearBasket) {
            if (scoring == "Parallel") {
                follower.followPath(ITDCoordinates.PATH_RED_PARALLEL_DEPO_TO_INTAKE_NEAR, true);
            } else if (scoring == "Perpendicular") {
                follower.followPath(ITDCoordinates.PATH_RED_PERPENDICULAR_DEPO_TO_INTAKE_NEAR, true);
            } else if (scoring == "Diagonal") {
                follower.followPath(ITDCoordinates.PATH_RED_DIAGONAL_DEPO_TO_INTAKE_NEAR, true);
            }
        } else {
            if (scoring == "Parallel") {
                follower.followPath(ITDCoordinates.PATH_RED_PARALLEL_DEPO_TO_INTAKE_FAR, true);
            } else if (scoring == "Perpendicular") {
                follower.followPath(ITDCoordinates.PATH_RED_PERPENDICULAR_DEPO_TO_INTAKE_FAR, true);
            } else if (scoring == "Diagonal") {
                follower.followPath(ITDCoordinates.PATH_RED_DIAGONAL_DEPO_TO_INTAKE_FAR, true);
            }
        }

        if (!follower.isBusy()) {
            intakeFromSubmersible(useWebcam);
        }
    }

    public void intakeFromSubmersibleBlue(boolean useWebcam) {
        if (startNearBasket) {
            if (scoring == "Parallel") {
                follower.followPath(ITDCoordinates.PATH_BLUE_PARALLEL_DEPO_TO_INTAKE_NEAR, true);
            } else if (scoring == "Perpendicular") {
                follower.followPath(ITDCoordinates.PATH_BLUE_PERPENDICULAR_DEPO_TO_INTAKE_NEAR, true);
            } else if (scoring == "Diagonal") {
                follower.followPath(ITDCoordinates.PATH_BLUE_DIAGONAL_DEPO_TO_INTAKE_NEAR, true);
            }
        } else {
            if (scoring == "Parallel") {
                follower.followPath(ITDCoordinates.PATH_BLUE_PARALLEL_DEPO_TO_INTAKE_FAR, true);
            } else if (scoring == "Perpendicular") {
                follower.followPath(ITDCoordinates.PATH_BLUE_PERPENDICULAR_DEPO_TO_INTAKE_FAR, true);
            } else if (scoring == "Diagonal") {
                follower.followPath(ITDCoordinates.PATH_BLUE_DIAGONAL_DEPO_TO_INTAKE_FAR, true);
            }
        }

        if (!follower.isBusy()) {
            intakeFromSubmersible(useWebcam);
        }
    }

    public void parkBlue() {
        if (startNearBasket) {
            if (scoring == "Parallel") {
                follower.followPath(ITDCoordinates.PATH_BLUE_PARALLEL_DEPO_TO_INTAKE_NEAR, true);
            } else if (scoring == "Perpendicular") {
                follower.followPath(ITDCoordinates.PATH_BLUE_PERPENDICULAR_DEPO_TO_INTAKE_NEAR, true);
            } else if (scoring == "Diagonal") {
                follower.followPath(ITDCoordinates.PATH_BLUE_DIAGONAL_DEPO_TO_INTAKE_NEAR, true);
            }
        } else {
            if (scoring == "Parallel") {
                follower.followPath(ITDCoordinates.PATH_BLUE_PARALLEL_DEPO_TO_INTAKE_FAR, true);
            } else if (scoring == "Perpendicular") {
                follower.followPath(ITDCoordinates.PATH_BLUE_PERPENDICULAR_DEPO_TO_INTAKE_FAR, true);
            } else if (scoring == "Diagonal") {
                follower.followPath(ITDCoordinates.PATH_BLUE_DIAGONAL_DEPO_TO_INTAKE_FAR, true);
            }
        }

        robot.prepareForTeleOp(follower.getPose());
    }

    public void parkRed() {
        if (startNearBasket) {
            if (scoring == "Parallel") {
                follower.followPath(ITDCoordinates.PATH_BLUE_PARALLEL_DEPO_TO_INTAKE_NEAR, true);
            } else if (scoring == "Perpendicular") {
                follower.followPath(ITDCoordinates.PATH_BLUE_PERPENDICULAR_DEPO_TO_INTAKE_NEAR, true);
            } else if (scoring == "Diagonal") {
                follower.followPath(ITDCoordinates.PATH_BLUE_DIAGONAL_DEPO_TO_INTAKE_NEAR, true);
            }
        } else {
            if (scoring == "Parallel") {
                follower.followPath(ITDCoordinates.PATH_BLUE_PARALLEL_DEPO_TO_INTAKE_FAR, true);
            } else if (scoring == "Perpendicular") {
                follower.followPath(ITDCoordinates.PATH_BLUE_PERPENDICULAR_DEPO_TO_INTAKE_FAR, true);
            } else if (scoring == "Diagonal") {
                follower.followPath(ITDCoordinates.PATH_BLUE_DIAGONAL_DEPO_TO_INTAKE_FAR, true);
            }
        }

        robot.prepareForTeleOp(follower.getPose());
    }
}
