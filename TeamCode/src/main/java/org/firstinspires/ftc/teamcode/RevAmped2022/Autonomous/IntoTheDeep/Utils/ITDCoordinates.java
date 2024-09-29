package org.firstinspires.ftc.teamcode.RevAmped2022.Autonomous.IntoTheDeep.Utils;

import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierCurve;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;

public interface ITDCoordinates {
    //Starting Positions
    Pose RED_BASKET_SIDE_START_POSITION = new Pose(0,0,0);
    Pose RED_FAR_SIDE_START_POSITION = new Pose(0,0,0);
    Pose BLUE_BASKET_SIDE_START_POSITION = new Pose(0,0,0);
    Pose BLUE_FAR_SIDE_START_POSITION = new Pose(0,0,0);

    //Intake Positions
    //Blocks 1,2,3,4,5,6 are the samples preset on the field ordered by distance to basket wall. 1,2,3 are alliance-specific and 4,5,6 are yellow
    Pose INTAKE_RED_BLOCK_1 = new Pose(0,0,0);
    Pose INTAKE_RED_BLOCK_2 = new Pose(0,0,0);
    Pose INTAKE_RED_BLOCK_3 = new Pose(0,0,0);
    Pose INTAKE_BLUE_BLOCK_1 = new Pose(0,0,0);
    Pose INTAKE_BLUE_BLOCK_2 = new Pose(0,0,0);
    Pose INTAKE_BLUE_BLOCK_3 = new Pose(0,0,0);

    //Preset SampleDetection Intake
    Path PATH_INTAKE_RED_BLOCK_1_FROM_PARALLEL_DEPO = new Path(new BezierCurve());
    Path PATH_INTAKE_RED_BLOCK_1_FROM_PERPENDICULAR_DEPO = new Path(new BezierCurve());
    Path PATH_INTAKE_RED_BLOCK_1_FROM_DIAGONAL_DEPO = new Path(new BezierCurve());
    Path PATH_INTAKE_RED_BLOCK_2_FROM_PARALLEL_DEPO = new Path(new BezierCurve());
    Path PATH_INTAKE_RED_BLOCK_2_FROM_PERPENDICULAR_DEPO = new Path(new BezierCurve());
    Path PATH_INTAKE_RED_BLOCK_2_FROM_DIAGONAL_DEPO = new Path(new BezierCurve());
    Path PATH_INTAKE_RED_BLOCK_3_FROM_PARALLEL_DEPO = new Path(new BezierCurve());
    Path PATH_INTAKE_RED_BLOCK_3_FROM_PERPENDICULAR_DEPO = new Path(new BezierCurve());
    Path PATH_INTAKE_RED_BLOCK_3_FROM_DIAGONAL_DEPO = new Path(new BezierCurve());
    Path PATH_INTAKE_BLUE_BLOCK_1_FROM_PARALLEL_DEPO = new Path(new BezierCurve());
    Path PATH_INTAKE_BLUE_BLOCK_1_FROM_PERPENDICULAR_DEPO = new Path(new BezierCurve());
    Path PATH_INTAKE_BLUE_BLOCK_1_FROM_DIAGONAL_DEPO = new Path(new BezierCurve());
    Path PATH_INTAKE_BLUE_BLOCK_2_FROM_PARALLEL_DEPO = new Path(new BezierCurve());
    Path PATH_INTAKE_BLUE_BLOCK_2_FROM_PERPENDICULAR_DEPO = new Path(new BezierCurve());
    Path PATH_INTAKE_BLUE_BLOCK_2_FROM_DIAGONAL_DEPO = new Path(new BezierCurve());Path PATH_INTAKE_BLUE_BLOCK_2 = new Path(new BezierCurve());
    Path PATH_INTAKE_BLUE_BLOCK_3_FROM_PARALLEL_DEPO = new Path(new BezierCurve());
    Path PATH_INTAKE_BLUE_BLOCK_3_FROM_PERPENDICULAR_DEPO = new Path(new BezierCurve());
    Path PATH_INTAKE_BLUE_BLOCK_3_FROM_DIAGONAL_DEPO = new Path(new BezierCurve());

    //Basket Positions
    //Start Positions are Parallel
    Pose RED_BASKET_PARALLEL_DEPO = new Pose();
    Pose RED_BASKET_PERPENDICULAR_DEPO = new Pose();
    Pose RED_BASKET_DIAGONAL_DEPO = new Pose();
    Pose BLUE_BASKET_PARALLEL = new Pose();
    Pose BLUE_BASKET_PERPENDICULAR = new Pose();
    Pose BLUE_BASKET_DIAGONAL = new Pose();
    Path PATH_BLUE_BASKET_PARALLEL_SCORE = new Path(new BezierCurve());
    Path PATH_BLUE_BASKET_PERPENDICULAR_SCORE = new Path(new BezierCurve());
    Path PATH_BLUE_BASKET_DIAGONAL_SCORE = new Path(new BezierCurve());
    Path PATH_RED_BASKET_PARALLEL_SCORE = new Path(new BezierCurve());
    Path PATH_RED_BASKET_PERPENDICULAR_SCORE = new Path(new BezierCurve());
    Path PATH_RED_BASKET_DIAGONAL_SCORE = new Path(new BezierCurve());

    //Sample1Deposit
    Path PATH_RED_BASKET_SAMPLE1_DIAGONAL_DEPOSIT = new Path(new BezierLine(new Point(new Pose()), new Point(new Pose())));
    Path PATH_RED_BASKET_SAMPLE1_PARALLEL_DEPOSIT = new Path(new BezierLine(new Point(new Pose()), new Point(new Pose())));
    Path PATH_RED_BASKET_SAMPLE1_PERPENDICULAR_DEPOSIT = new Path(new BezierLine(new Point(new Pose()), new Point(new Pose())));
    Path PATH_BLUE_BASKET_SAMPLE1_DIAGONAL_DEPOSIT = new Path(new BezierLine(new Point(new Pose()), new Point(new Pose())));
    Path PATH_BLUE_BASKET_SAMPLE1_PERPENDICULAR_DEPOSIT = new Path(new BezierLine(new Point(new Pose()), new Point(new Pose())));
    Path PATH_BLUE_BASKET_SAMPLE1_PARALLEL_DEPOSIT = new Path(new BezierLine(new Point(new Pose()), new Point(new Pose())));

    //Sample2Deposit
    Path PATH_RED_BASKET_SAMPLE2_DIAGONAL_DEPOSIT = new Path(new BezierLine(new Point(new Pose()), new Point(new Pose())));
    Path PATH_RED_BASKET_SAMPLE2_PARALLEL_DEPOSIT = new Path(new BezierLine(new Point(new Pose()), new Point(new Pose())));
    Path PATH_RED_BASKET_SAMPLE2_PERPENDICULAR_DEPOSIT = new Path(new BezierLine(new Point(new Pose()), new Point(new Pose())));
    Path PATH_BLUE_BASKET_SAMPLE2_DIAGONAL_DEPOSIT = new Path(new BezierLine(new Point(new Pose()), new Point(new Pose())));
    Path PATH_BLUE_BASKET_SAMPLE2_PERPENDICULAR_DEPOSIT = new Path(new BezierLine(new Point(new Pose()), new Point(new Pose())));
    Path PATH_BLUE_BASKET_SAMPLE2_PARALLEL_DEPOSIT = new Path(new BezierLine(new Point(new Pose()), new Point(new Pose())));

    //Sample3Deposit
    Path PATH_RED_BASKET_SAMPLE3_DIAGONAL_DEPOSIT = new Path(new BezierLine(new Point(new Pose()), new Point(new Pose())));
    Path PATH_RED_BASKET_SAMPLE3_PARALLEL_DEPOSIT = new Path(new BezierLine(new Point(new Pose()), new Point(new Pose())));
    Path PATH_RED_BASKET_SAMPLE3_PERPENDICULAR_DEPOSIT = new Path(new BezierLine(new Point(new Pose()), new Point(new Pose())));
    Path PATH_BLUE_BASKET_SAMPLE3_DIAGONAL_DEPOSIT = new Path(new BezierLine(new Point(new Pose()), new Point(new Pose())));
    Path PATH_BLUE_BASKET_SAMPLE3_PERPENDICULAR_DEPOSIT = new Path(new BezierLine(new Point(new Pose()), new Point(new Pose())));
    Path PATH_BLUE_BASKET_SAMPLE3_PARALLEL_DEPOSIT = new Path(new BezierLine(new Point(new Pose()), new Point(new Pose())));

    //Specimen Depo Positions
    Pose RED_BASKET_SIDE_SPECIMEN_DEPOSIT = new Pose();
    Pose RED_FAR_SIDE_SPECIMEN_DEPOSIT = new Pose();
    Pose BLUE_BASKET_SIDE_SPECIMEN_DEPOSIT = new Pose();
    Pose BLUE_FAR_SIDE_SPECIMEN_DEPOSIT = new Pose();
    Path PATH_BLUE_BASKET_SIDE_SCORE_SPECIMEN = new Path(new BezierCurve(new Point(BLUE_BASKET_SIDE_START_POSITION), new Point(BLUE_BASKET_SIDE_SPECIMEN_DEPOSIT)));
    Path PATH_BLUE_FAR_SIDE_SCORE_SPECIMEN = new Path(new BezierCurve(new Point(BLUE_FAR_SIDE_START_POSITION), new Point(BLUE_FAR_SIDE_SPECIMEN_DEPOSIT)));
    Path PATH_RED_BASKET_SIDE_SCORE_SPECIMEN = new Path(new BezierCurve(new Point(RED_BASKET_SIDE_START_POSITION), new Point(RED_BASKET_SIDE_SPECIMEN_DEPOSIT)));
    Path PATH_RED_FAR_SIDE_SCORE_SPECIMEN = new Path(new BezierCurve(new Point(RED_FAR_SIDE_START_POSITION), new Point(RED_FAR_SIDE_SPECIMEN_DEPOSIT)));

    //Intake
    Path PATH_BLUE_DIAGONAL_DEPO_TO_INTAKE_NEAR = new Path(new BezierCurve());
    Path PATH_BLUE_PARALLEL_DEPO_TO_INTAKE_NEAR = new Path(new BezierCurve());
    Path PATH_BLUE_PERPENDICULAR_DEPO_TO_INTAKE_NEAR = new Path(new BezierCurve());
    Path PATH_RED_DIAGONAL_DEPO_TO_INTAKE_NEAR = new Path(new BezierCurve());
    Path PATH_RED_PARALLEL_DEPO_TO_INTAKE_NEAR = new Path(new BezierCurve());
    Path PATH_RED_PERPENDICULAR_DEPO_TO_INTAKE_NEAR = new Path(new BezierCurve());
    Path PATH_BLUE_DIAGONAL_DEPO_TO_INTAKE_FAR = new Path(new BezierCurve());
    Path PATH_BLUE_PARALLEL_DEPO_TO_INTAKE_FAR = new Path(new BezierCurve());
    Path PATH_BLUE_PERPENDICULAR_DEPO_TO_INTAKE_FAR = new Path(new BezierCurve());
    Path PATH_RED_DIAGONAL_DEPO_TO_INTAKE_FAR = new Path(new BezierCurve());
    Path PATH_RED_PARALLEL_DEPO_TO_INTAKE_FAR = new Path(new BezierCurve());
    Path PATH_RED_PERPENDICULAR_DEPO_TO_INTAKE_FAR = new Path(new BezierCurve());
}
