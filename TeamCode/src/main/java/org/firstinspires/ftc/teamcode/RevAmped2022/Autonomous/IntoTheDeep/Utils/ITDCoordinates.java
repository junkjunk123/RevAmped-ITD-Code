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
    Pose INTAKE_RED_BLOCK_4 = new Pose(0,0,0);
    Pose INTAKE_RED_BLOCK_5 = new Pose(0,0,0);
    Pose INTAKE_RED_BLOCK_6 = new Pose(0,0,0);
    Pose INTAKE_BLUE_BLOCK_1 = new Pose(0,0,0);
    Pose INTAKE_BLUE_BLOCK_2 = new Pose(0,0,0);
    Pose INTAKE_BLUE_BLOCK_3 = new Pose(0,0,0);

    Pose RED_INTAKE_SPECIMENSIDE_NEAR = new Pose(0,0,0);
    Pose RED_INTAKE_SPECIMENSIDE_FAR = new Pose(0,0,0);
    Pose RED_INTAKE_HANGSIDE_NEAR = new Pose(0,0,0);
    Pose BLUE_INTAKE_SPECIMENSIDE_NEAR = new Pose(0,0,0);
    Pose BLUE_INTAKE_SPECIMENSIDE_FAR = new Pose(0,0,0);
    Pose BLUE_INTAKE_HANGSIDE_NEAR = new Pose(0,0,0);

    //Basket Positions
    //Start Positions are Parallel
    Pose RED_BASKET_PARALLEL_DEPO = new Pose();
    Pose RED_BASKET_PERPENDICULAR_DEPO = new Pose();
    Pose RED_BASKET_DIAGONAL_DEPO = new Pose();
    Pose BLUE_BASKET_PARALLEL = new Pose();
    Pose BLUE_BASKET_PERPENDICULAR = new Pose();
    Pose BLUE_BASKET_DIAGONAL = new Pose();

    //Specimen Depo Positions
    Pose RED_BASKET_SIDE_SPECIMEN_DEPOSIT = new Pose();
    Pose RED_FAR_SIDE_SPECIMEN_DEPOSIT = new Pose();
    Pose BLUE_BASKET_SIDE_SPECIMEN_DEPOSIT = new Pose();
    Pose BLUE_FAR_SIDE_SPECIMEN_DEPOSIT = new Pose();

    //Specimen Intake Positions
    Pose RED_SPECIMEN_INTAKE = new Pose();
    Pose BLUE_SPECIMEN_INTAKE = new Pose();
}
