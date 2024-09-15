package org.firstinspires.ftc.teamcode.RevAmped2022.Autonomous.Centerstage;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.RevAmped2022.Utils.sensors.HSVData;
import org.firstinspires.ftc.teamcode.RevAmped2022.Utils.sensors.PipelineRedSide;
import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;
import org.firstinspires.ftc.teamcode.roadrunner.trajectorysequence.TrajectorySequence;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;

import revAmped.components.CenterStageRobot.Mechanisms.AutoRedRobotRevAmpedCS;
import revAmped.config.CenterStageConstants;
import revAmped.linear.util.SelectLinear;

@Autonomous(group = "drive")
@Disabled
public class RedCSLeagueChampAuto extends LinearOpMode {
    private AutoRedRobotRevAmpedCS robot;
    private OpenCvCamera webcam;
    private PipelineRedSide redSide;
    private static int OVERWRITTEN_MAX_VEL = 45;
    private static int LOWER_ACC = 45;
    private static double LOWER_ANGLE_VEL = Math.toRadians(70);
    public int target = 0;
    public int targeth = 0;

    private enum Door{
        CLOSE,
        OPEN,
    }

    TrajectorySequence park_to_mark_drop_mid;
    TrajectorySequence park_to_mark_drop_left;
    TrajectorySequence park_to_mark_drop_right;

    TrajectorySequence go_to_park;

    TrajectorySequence go_get_cycle_mid;
    TrajectorySequence go_get_cycle_right;
    TrajectorySequence go_get_cycle_left;

    TrajectorySequence turn_to_next_stack;
    TrajectorySequence go_to_park_near;
    TrajectorySequence go_to_park_mid;
    TrajectorySequence drop_first_cycle_right;
    TrajectorySequence drop_first_cycle_mid;
    TrajectorySequence drop_first_cycle_left;
    TrajectorySequence go_get_2nd_cycle;
    TrajectorySequence go_get_2nd_cycle_left;
    TrajectorySequence go_get_2nd_cycle_right;
    TrajectorySequence drop_2nd_cycle_mid;
    TrajectorySequence drop_2nd_cycle_left;
    TrajectorySequence drop_2nd_cycle_right;

    private enum State{
        PARK_TO_MARK,
        GO_TO_ELEMENT,
        MARK_TO_BACKDROP,

        GO_TO_CYCLE,
        GOTO_DROP_FIRST_CYCLE,

        GO_TO_2ND_CYCLE,

        DROP_2ND_CYCLE,
        PARK,
        IDLE,
        WAIT0,
        DROP_PURPLE_PIXEL,
        DROP_PRELOAD_PIXEL_ONTO_BACKDROP,
        COLLECT_PIXEL,
        COLLECT_2ND_PIXEL,
        DROP_FIRST_CYCLE_PIXEL_ONTO_BACKDROP,
        DROP_2ND_CYCLE_PIXEL_ONTO_BACKDROP,

        TURN_TO_NEXT_STACK,
    }

    State currentState = State.IDLE;
    Door doorStatus = Door.OPEN;
    boolean isPathPlanning = false;
    boolean isFirstTime = false;
    String pos = "MID";

    long firstDetect = Integer.MAX_VALUE;
    boolean bruhwhyamihere = false;
    long timestampbruhwhyamihere = 0;
    String depoTurnPos = "LEFT_EXTREME";
    @Override
    public void runOpMode() throws InterruptedException {
        try {
            if(!isPathPlanning) {
                robot = new AutoRedRobotRevAmpedCS(this);
            }else {
                robot = null;
            }
            SampleMecanumDrive drive = new SampleMecanumDrive(hardwareMap);
            int cameraMonitorViewId = hardwareMap.appContext.getResources().getIdentifier("cameraMonitorViewId", "id", hardwareMap.appContext.getPackageName());
            webcam = OpenCvCameraFactory.getInstance().createWebcam(hardwareMap.get(WebcamName.class, "webcam"), cameraMonitorViewId);
            webcam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener()
            {
                @Override
                public void onOpened()
                {
                    webcam.startStreaming(1280, 720, OpenCvCameraRotation.UPSIDE_DOWN);
                }
                @Override
                public  void  onError(int errorCode)
                {
                    RobotLog.vv("OpenCV error code", String.valueOf(errorCode));
                }
            });

            //setup default value for pathplaning
            boolean isRed = true;
            String parking = "Near";
            boolean isParkNear  = parking.equalsIgnoreCase("Near") ? true:false;
            boolean isParkFar  = parking.equalsIgnoreCase("Far") ? true:false;
            boolean isParkMid  = parking.equalsIgnoreCase("Middle")? true: false;
            if(!isPathPlanning) {
                //clamp the initial block
                SelectLinear sl = new SelectLinear(this);
                isRed = sl.selectAlliance();
                parking = sl.selectParking();
                isParkNear = parking.equalsIgnoreCase("Near") ? true : false;
                isParkFar = parking.equalsIgnoreCase("Far") ? true : false;
                isParkMid = parking.equalsIgnoreCase("Middle") ? true : false;
            }

            if (isParkNear) {
                telemetry.addData("Park Near?", isParkNear);
            }else if (isParkFar){
                telemetry.addData("Park Far?", isParkFar);
            }else {
                telemetry.addData("Park Middle?", isParkMid);
            }

            telemetry.addData("Red Alliance?", isRed);
            telemetry.addData("Mode", "waiting for start");
            telemetry.update();

            try {
                if (isRed) {
                    redSide = new PipelineRedSide();
                    webcam.setPipeline(redSide);

                    Pose2d startPose = new Pose2d(15, -65, Math.toRadians(270));
                    drive.setPoseEstimate(startPose);

                    //red
                    park_to_mark_drop_mid = drive.trajectorySequenceBuilder(startPose).setReversed(true)
                            .lineToLinearHeading(new Pose2d(19, -37, Math.toRadians(180))) //avoid moving team element
                            .addDisplacementMarker( () -> {
                                if(!isPathPlanning) {
                                    robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLERIGHTOUT);
                                }
                            })
                            .waitSeconds(0.5) // drop pixel
                            .lineToLinearHeading(new Pose2d(51.65, -40.5, Math.toRadians(180)))
                            .addTemporalMarker(0.6, () -> {
                                target = CenterStageConstants.AUTO_SLIDES+25;
                            })
                            .addTemporalMarker(1.2, () -> {
                                if (!isPathPlanning) {
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_LEFT_EXTREME);
                                }
                            })
                            .build();
                    //red
                    park_to_mark_drop_right = drive.trajectorySequenceBuilder(startPose).setReversed(true)
                            .lineToLinearHeading(new Pose2d(26, -48.25, Math.toRadians(180)))
                            .addDisplacementMarker( () -> {
                                if(!isPathPlanning) {
                                    robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLERIGHTOUT);
                                }
                            })
                            .waitSeconds(0.5)
                            .lineToLinearHeading(new Pose2d(51.25, -47.75, Math.toRadians(180)))
                            .addTemporalMarker(0.6, () -> {
                                target = CenterStageConstants.AUTO_SLIDES + 100;
                            })
                            .addTemporalMarker(1.2, () -> {
                                if (!isPathPlanning) {
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_LEFT_EXTREME);
                                }
                            })
                            .build();
                    //red
                    park_to_mark_drop_left = drive.trajectorySequenceBuilder(startPose).setReversed(true)
                            .splineToConstantHeading(new Vector2d(11.5,-33), Math.toRadians(90))
                            .addDisplacementMarker( () -> {
                                if(!isPathPlanning) {
                                    robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLERIGHTOUT);
                                }
                            })
                            .waitSeconds(0.25)
                            .lineToSplineHeading(new Pose2d(52.75, -32, Math.toRadians(180)))
                            .addTemporalMarker(0.6, () -> {
                                target = CenterStageConstants.AUTO_SLIDES+25;
                            })
                            .addTemporalMarker(1.2, () -> {
                                if (!isPathPlanning) {
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_RIGHT_EXTREME);
                                }
                            })
                            .build();
                    //RED
                    go_get_cycle_mid = drive.trajectorySequenceBuilder(park_to_mark_drop_mid.end())
//                            .splineTo(new Vector2d(20, -14), Math.toRadians(178))
//                            .splineTo(new Vector2d(-32, -14), Math.toRadians(178))
                            .lineToLinearHeading(new Pose2d(30, -13.5, Math.toRadians(180)))
                            .lineToLinearHeading(new Pose2d(-31.75,-13.5, Math.toRadians(175)))
                            .addTemporalMarker(0.1, () -> {
                                if(!isPathPlanning) {
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                                }
                            })
                            .addTemporalMarker(0.3, () -> {
                                target = CenterStageConstants.INIT;
                            }).addTemporalMarker(0.75, 0.0, () -> {
                                //  will run % of the way through the path, plus 0 seconds
                                targeth = CenterStageConstants.AUTO_HSLIDES_OUT;
                            }).addTemporalMarker(0.99, 0.0, () -> {
                                if(!isPathPlanning) {
                                    //  will run 90% of the way through the path, plus 0 seconds
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_5STACK);
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_5STACK);
                                    robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
                                }
                            })
                            .build();
                    //red
                    go_get_cycle_left = drive.trajectorySequenceBuilder(park_to_mark_drop_left.end())
//                            .splineTo(new Vector2d(20, -14), Math.toRadians(180))
//                            .splineTo(new Vector2d(-32, -14), Math.toRadians(180))
                            .lineToLinearHeading(new Pose2d(20, -15, Math.toRadians(180)))
                            .lineToLinearHeading(new Pose2d(-32.25,-17, Math.toRadians(180)))
                            .addTemporalMarker(0.1, () -> {
                                if(!isPathPlanning) {
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                                }
                            })
                            .addTemporalMarker(0.3, () -> {
                                target = CenterStageConstants.INIT;
                            }).addTemporalMarker(0.75, 0.0, () -> {
                                //  will run % of the way through the path, plus 0 seconds
                                targeth = CenterStageConstants.AUTO_HSLIDES_OUT;
                            }).addTemporalMarker(0.99, 0.0, () -> {
                                if(!isPathPlanning) {
                                    //  will run 90% of the way through the path, plus 0 seconds
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_5STACK);
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_5STACK);
                                    robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
                                }
                            })
                            .build();
                    //red
                    go_get_cycle_right = drive.trajectorySequenceBuilder(park_to_mark_drop_right.end())
//                            .splineTo(new Vector2d(20, -13.5), Math.toRadians(180))
//                            .splineTo(new Vector2d(-32, -13.5), Math.toRadians(180))
                            .lineToLinearHeading(new Pose2d(30, -13.5, Math.toRadians(180)))
                            .lineToLinearHeading(new Pose2d(-31.75,-13.25, Math.toRadians(175)))
                            .addTemporalMarker(0.1, () -> {
                                if(!isPathPlanning) {
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                                }
                            })
                            .addTemporalMarker(0.3, () -> {
                                target = CenterStageConstants.INIT;
                            }).addTemporalMarker(0.75, 0.0, () -> {
                                //  will run % of the way through the path, plus 0 seconds
                                targeth = CenterStageConstants.AUTO_HSLIDES_OUT;
                            }).addTemporalMarker(0.99, 0.0, () -> {
                                if(!isPathPlanning) {
                                    //  will run 90% of the way through the path, plus 0 seconds
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_5STACK);
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_5STACK);
                                    robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
                                }
                            })
                            .build();

                    drop_first_cycle_right = drive.trajectorySequenceBuilder(go_get_cycle_mid.end()).setReversed(true)
//                            .splineTo(new Vector2d(20, -13), Math.toRadians(0))
//                            .splineTo(new Vector2d(49.5, -38.5), Math.toRadians(0))
                            .lineToLinearHeading(new Pose2d(30, -13.5, Math.toRadians(180)))
                            .addDisplacementMarker( () -> {
                                bruhwhyamihere = true;
                                target = CenterStageConstants.AUTO_SLIDES + 300;
                                timestampbruhwhyamihere = System.currentTimeMillis();
                                depoTurnPos = "MIDDLE";
                            })
                            .lineToLinearHeading(new Pose2d(49.25,-40, Math.toRadians(180)))
                            .addTemporalMarker(0.1, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_MIDDLE);
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                                }
                            })
                            .addTemporalMarker(0.15, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                                }
                            })
                            .addTemporalMarker(0.2, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intake.setPower(-0.1f);
                                }
                            })
                            .addTemporalMarker(0.3, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DEPO);
                                    robot.intake.setPower(1f);
                                }
                            })
                            .addTemporalMarker(0.32, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_OPEN);
                                }
                            })
                            .addTemporalMarker(0.4, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intake.setPower(0f);
                                    robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_CLOSE);
                                    robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_CLOSE);
                                }
                            })
                            .addTemporalMarker(1, 0.0, () -> {
                                if(!isPathPlanning) {
                                    robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
                                    robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                                }
                            })
                            .build();
                    //red
                    drop_first_cycle_mid = drive.trajectorySequenceBuilder(go_get_cycle_mid.end()).setReversed(true)
//                            .splineTo(new Vector2d(20, -13), Math.toRadians(0))
//                            .splineTo(new Vector2d(49.5, -38.5), Math.toRadians(0))
                            .lineToLinearHeading(new Pose2d(30, -13.5, Math.toRadians(180)))
                            .addDisplacementMarker( () -> {
                                bruhwhyamihere = true;
                                target = CenterStageConstants.AUTO_SLIDES + 300;
                                timestampbruhwhyamihere = System.currentTimeMillis();
                                depoTurnPos = "LEFT_EXTREME";
                            })
                            .lineToLinearHeading(new Pose2d(50.05,-36.5, Math.toRadians(180)))
                            .addTemporalMarker(0.1, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_MIDDLE);
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                                }
                            })
                            .addTemporalMarker(0.15, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                                }
                            })
                            .addTemporalMarker(0.2, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intake.setPower(-0.1f);
                                }
                            })
                            .addTemporalMarker(0.3, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DEPO);
                                    robot.intake.setPower(1f);
                                }
                            })
                            .addTemporalMarker(0.32, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_OPEN);
                                }
                            })
                            .addTemporalMarker(0.4, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intake.setPower(0f);
                                    robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_CLOSE);
                                    robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_CLOSE);
                                }
                            })
                            .addTemporalMarker(1, 0.0, () -> {
                                if(!isPathPlanning) {
                                    robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
                                    robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                                }
                            })
                            .build();

                    drop_first_cycle_left = drive.trajectorySequenceBuilder(go_get_cycle_left.end()).setReversed(true)
//                            .splineTo(new Vector2d(20, -13), Math.toRadians(0))
//                            .splineTo(new Vector2d(49.5, -38.5), Math.toRadians(0))
                            .lineToLinearHeading(new Pose2d(30, -13.5, Math.toRadians(180)))
                            .addDisplacementMarker( () -> {
                                bruhwhyamihere = true;
                                target = CenterStageConstants.AUTO_SLIDES + 300;
                                timestampbruhwhyamihere = System.currentTimeMillis();
                                depoTurnPos = "MIDDLE";
                            })
                            .lineToLinearHeading(new Pose2d(49.8,-38.5, Math.toRadians(180)))
                            .addTemporalMarker(0.1, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_MIDDLE);
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                                }
                            })
                            .addTemporalMarker(0.15, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                                }
                            })
                            .addTemporalMarker(0.2, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intake.setPower(-0.1f);
                                }
                            })
                            .addTemporalMarker(0.3, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DEPO);
                                    robot.intake.setPower(1f);
                                }
                            })
                            .addTemporalMarker(0.32, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_OPEN);
                                }
                            })
                            .addTemporalMarker(0.4, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intake.setPower(0f);
                                    robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_CLOSE);
                                    robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_CLOSE);
                                }
                            })
                            .addTemporalMarker(1, 0.0, () -> {
                                if(!isPathPlanning) {
                                    robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
                                    robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                                }
                            })
                            .build();

                    //RED
                    go_get_2nd_cycle = drive.trajectorySequenceBuilder(drop_first_cycle_mid.end())
//                            .splineTo(new Vector2d(20, -14), Math.toRadians(178))
//                            .splineTo(new Vector2d(-32, -14), Math.toRadians(178))
                            .lineToLinearHeading(new Pose2d(49,-35, Math.toRadians(180)))
                            .lineToLinearHeading(new Pose2d(20, -13.5, Math.toRadians(180)))
                            .lineToLinearHeading(new Pose2d(-32.5,-13.5, Math.toRadians(175)))
                            .addTemporalMarker(0.1, () -> {
                                if(!isPathPlanning) {
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                                }
                            })
                            .addTemporalMarker(0.3, () -> {
                                target = CenterStageConstants.INIT;
                            }).addTemporalMarker(0.75, 0.0, () -> {
                                //  will run % of the way through the path, plus 0 seconds
                                targeth = CenterStageConstants.AUTO_HSLIDES_OUT;
                            }).addTemporalMarker(0.99, 0.0, () -> {
                                if(!isPathPlanning) {
                                    //  will run 90% of the way through the path, plus 0 seconds
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_3STACK);
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_3STACK);
                                    robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
                                }
                            })
                            .build();

                    go_get_2nd_cycle_left = drive.trajectorySequenceBuilder(drop_first_cycle_left.end())
//                            .splineTo(new Vector2d(20, -14), Math.toRadians(178))
//                            .splineTo(new Vector2d(-32, -14), Math.toRadians(178))
                            .lineToLinearHeading(new Pose2d(48.8,-38.5, Math.toRadians(180)))
                            .lineToLinearHeading(new Pose2d(20, -13.5, Math.toRadians(180)))
                            .lineToLinearHeading(new Pose2d(-30.8,-15.75, Math.toRadians(177)))
                            .addTemporalMarker(0.1, () -> {
                                if(!isPathPlanning) {
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                                }
                            })
                            .addTemporalMarker(0.3, () -> {
                                target = CenterStageConstants.INIT;
                            }).addTemporalMarker(0.75, 0.0, () -> {
                                //  will run % of the way through the path, plus 0 seconds
                                targeth = CenterStageConstants.AUTO_HSLIDES_OUT;
                            }).addTemporalMarker(0.99, 0.0, () -> {
                                if(!isPathPlanning) {
                                    //  will run 90% of the way through the path, plus 0 seconds
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_3STACK);
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_3STACK);
                                    robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
                                }
                            })
                            .build();

                    go_get_2nd_cycle_right = drive.trajectorySequenceBuilder(drop_first_cycle_right.end())
//                            .splineTo(new Vector2d(20, -14), Math.toRadians(178))
//                            .splineTo(new Vector2d(-32, -14), Math.toRadians(178))
                            .lineToLinearHeading(new Pose2d(48.75,-40, Math.toRadians(180)))
                            .lineToLinearHeading(new Pose2d(30, -13.5, Math.toRadians(180)))
                            .lineToLinearHeading(new Pose2d(-31.75,-14, Math.toRadians(175)))
                            .addTemporalMarker(0.1, () -> {
                                if(!isPathPlanning) {
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                                }
                            })
                            .addTemporalMarker(0.3, () -> {
                                target = CenterStageConstants.INIT;
                            }).addTemporalMarker(0.75, 0.0, () -> {
                                //  will run % of the way through the path, plus 0 seconds
                                targeth = CenterStageConstants.AUTO_HSLIDES_OUT;
                            }).addTemporalMarker(0.99, 0.0, () -> {
                                if(!isPathPlanning) {
                                    //  will run 90% of the way through the path, plus 0 seconds
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_3STACK);
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_3STACK);
                                    robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
                                }
                            })
                            .build();
                    //red
                    drop_2nd_cycle_mid = drive.trajectorySequenceBuilder(go_get_2nd_cycle.end()).setReversed(true)
//                            .splineTo(new Vector2d(20, -13), Math.toRadians(0))
//                            .splineTo(new Vector2d(50, -34), Math.toRadians(0))
                            .lineToLinearHeading(new Pose2d(30, -15, Math.toRadians(180)))
                            .addDisplacementMarker( () -> {
                                bruhwhyamihere = true;
                                target = CenterStageConstants.AUTO_SLIDES + 300;
                                timestampbruhwhyamihere = System.currentTimeMillis();
                                depoTurnPos = "LEFT_EXTREME";
                            })
                            .lineToLinearHeading(new Pose2d(50.4,-38, Math.toRadians(180)))
                            .addTemporalMarker(0.1, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_MIDDLE);
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                                }
                            })
                            .addTemporalMarker(0.15, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                                }
                            })
                            .addTemporalMarker(0.2, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intake.setPower(-0.1f);
                                }
                            })
                            .addTemporalMarker(0.3, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DEPO);
                                    robot.intake.setPower(1f);
                                }
                            })
                            .addTemporalMarker(0.32, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_OPEN);
                                }
                            })
                            .addTemporalMarker(0.4, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intake.setPower(0f);
                                    robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_CLOSE);
                                    robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_CLOSE);
                                }
                            })
                            .addTemporalMarker(1, 0.0, () -> {
                                if(!isPathPlanning) {
                                    robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
                                    robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                                }
                            })
                            .build();

                    drop_2nd_cycle_left = drive.trajectorySequenceBuilder(go_get_2nd_cycle_left.end()).setReversed(true)
//                            .splineTo(new Vector2d(20, -13), Math.toRadians(0))
//                            .splineTo(new Vector2d(50, -34), Math.toRadians(0))
                            .lineToLinearHeading(new Pose2d(20, -15, Math.toRadians(180)))
                            .addDisplacementMarker( () -> {
                                bruhwhyamihere = true;
                                target = CenterStageConstants.AUTO_SLIDES + 300;
                                timestampbruhwhyamihere = System.currentTimeMillis();
                                depoTurnPos = "MIDDLE";
                            })
                            .lineToLinearHeading(new Pose2d(49.5,-36, Math.toRadians(180)))
                            .addTemporalMarker(0.1, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_MIDDLE);
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                                }
                            })
                            .addTemporalMarker(0.15, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                                }
                            })
                            .addTemporalMarker(0.2, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intake.setPower(-0.1f);
                                }
                            })
                            .addTemporalMarker(0.3, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DEPO);
                                    robot.intake.setPower(1f);
                                }
                            })
                            .addTemporalMarker(0.32, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_OPEN);
                                }
                            })
                            .addTemporalMarker(0.4, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intake.setPower(0f);
                                    robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_CLOSE);
                                    robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_CLOSE);
                                }
                            })
                            .addTemporalMarker(1, 0.0, () -> {
                                if(!isPathPlanning) {
                                    robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
                                    robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                                }
                            })
                            .build();

                    drop_2nd_cycle_right = drive.trajectorySequenceBuilder(go_get_2nd_cycle_right.end()).setReversed(true)
//                            .splineTo(new Vector2d(20, -13), Math.toRadians(0))
//                            .splineTo(new Vector2d(50, -34), Math.toRadians(0))
                            .lineToLinearHeading(new Pose2d(20, -15, Math.toRadians(180)))
                            .addDisplacementMarker( () -> {
                                bruhwhyamihere = true;
                                target = CenterStageConstants.AUTO_SLIDES + 300;
                                timestampbruhwhyamihere = System.currentTimeMillis();
                                depoTurnPos = "MIDDLE";
                            })
                            .lineToLinearHeading(new Pose2d(48,-36, Math.toRadians(180)))
                            .addTemporalMarker(0.1, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_MIDDLE);
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                                }
                            })
                            .addTemporalMarker(0.15, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                                }
                            })
                            .addTemporalMarker(0.2, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intake.setPower(-0.1f);
                                }
                            })
                            .addTemporalMarker(0.3, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DEPO);
                                    robot.intake.setPower(1f);
                                }
                            })
                            .addTemporalMarker(0.32, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_OPEN);
                                }
                            })
                            .addTemporalMarker(0.4, 0.0,() -> {
                                if(!isPathPlanning) {
                                    robot.intake.setPower(0f);
                                    robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_CLOSE);
                                    robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_CLOSE);
                                }
                            })
                            .addTemporalMarker(1, 0.0, () -> {
                                if(!isPathPlanning) {
                                    robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
                                    robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                                }
                            })
                            .build();
                    //red
                    go_to_park_near = drive.trajectorySequenceBuilder(drop_2nd_cycle_mid.end())
                            .strafeRight(1)
                            .lineToSplineHeading(new Pose2d(45, -62, Math.toRadians(180)))
                            .addTemporalMarker(0.3, () -> {
                                if(!isPathPlanning) {
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                                }
                            })
                            .addTemporalMarker(0.5, () -> {
                                target = CenterStageConstants.INIT;
                            })
                            .build();
                    //RED
                    go_to_park_mid = drive.trajectorySequenceBuilder(drop_2nd_cycle_mid.end())
                            .strafeRight(1)
                            .lineToConstantHeading(new Vector2d(47, -38))
                            .addTemporalMarker(0,0, () -> {
                                if(!isPathPlanning) {
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                                }
                            })
                            .build();


                    go_to_park = drive.trajectorySequenceBuilder(drop_2nd_cycle_mid.end())
                            .strafeRight(1)
                            .lineToSplineHeading(new Pose2d(45, -15, Math.toRadians(180)))
                            .addTemporalMarker(0.3, () -> {
                                if(!isPathPlanning) {
                                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
                                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                                }
                            })
                            .addTemporalMarker(0.5, () -> {
                                target = CenterStageConstants.INIT;
                            })
                            .build();

                }

                if (!isPathPlanning) {
                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                    robot.slides.resetPosition();
                }

            } catch (Exception e) {
                telemetry.addData("exception", e.getMessage());
                telemetry.update();
                RobotLog.vv("Exception in create trajectory:", e.getMessage());
            }
            //wait time
            ElapsedTime waitTimer1 = new ElapsedTime();
            if(!isPathPlanning) {
                robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                robot.hslides.resetPosition();
            }

            while (opModeInInit()) {
                telemetry.addData("hsv1", HSVData.getHsv1());
                telemetry.addData("hsv2", HSVData.getHsv2());
                telemetry.addData("hsv3", HSVData.getHsv3());
//                telemetry.addData("POSITION", HSVData.POSITION);
                telemetry.update();
            }

            waitForStart();

            if (!isPathPlanning) {
                robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_CLOSE);
                robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_CLOSE);
            }

            if(isPathPlanning) {
                pos = "LEFT"; //force to setup team element position when path planning.
            }else {
                    if (redSide.position == PipelineRedSide.Position.LEFT) pos = "LEFT";
                    else if (redSide.position == PipelineRedSide.Position.MIDDLE) pos = "MID";
                    else if (redSide.position == PipelineRedSide.Position.RIGHT) pos = "RIGHT";
            }
            if (isStopRequested()) return;

            if(pos == "MID") {
                drive.followTrajectorySequenceAsync(park_to_mark_drop_mid);
            }else if (pos == "RIGHT") {
                drive.followTrajectorySequenceAsync(park_to_mark_drop_right);
            } else if (pos == "LEFT") {
                drive.followTrajectorySequenceAsync(park_to_mark_drop_left);
            }
            waitTimer1.reset();
            currentState = State.PARK_TO_MARK;

            while (opModeIsActive() && !isStopRequested()) {
                switch (currentState) {
                    case PARK_TO_MARK:
                        //slowly push out purple pixel here
                        if (!isPathPlanning && !isRed && robot.purplePixelDropper.getPosition() < (CenterStageConstants.PURPLERIGHTOUT - (10/255f))) {
                            int temp = (int) (waitTimer1.milliseconds() / 35);
                            robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLERIGHTIN + ((1 * temp) / 255f));
                        }
                        else if(!isPathPlanning && isRed && robot.purplePixelDropper.getPosition() > (CenterStageConstants.PURPLERIGHTOUT + (5/255f))){
                            int temp = (int) (waitTimer1.milliseconds() / 35);
                            robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLERIGHTIN - ((1 * temp) / 255f));
                        }
                        if ((isPathPlanning && waitTimer1.milliseconds()>8000) || !drive.isBusy()) {
                            waitTimer1.reset();
                            currentState = State.DROP_PRELOAD_PIXEL_ONTO_BACKDROP;
                        }
                        break;
                    case DROP_PRELOAD_PIXEL_ONTO_BACKDROP:
                        if(!isPathPlanning) {
                            robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                            robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
                        }
                        if(!isPathPlanning && waitTimer1.milliseconds() >= 400 && waitTimer1.milliseconds() < 1000){
                            target = CenterStageConstants.AUTO_SLIDES + 500;
                            robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                        }
                        if (isPathPlanning || waitTimer1.milliseconds() >= 1000) {
                            if (!isPathPlanning) {
                                robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
                            }
                            if(pos == "MID") {
                                drive.followTrajectorySequenceAsync(go_get_cycle_mid);
                            }else if (pos == "LEFT") {
                                drive.followTrajectorySequenceAsync(go_get_cycle_left);
                            }else {
                                drive.followTrajectorySequenceAsync(go_get_cycle_right);
                            }
                            waitTimer1.reset();
                            currentState = State.GO_TO_CYCLE;
                        }
                        break;
                    case GO_TO_CYCLE:
                        if ((isPathPlanning && waitTimer1.milliseconds()>=2000) || !drive.isBusy()) {
                            waitTimer1.reset();
                            currentState = State.COLLECT_PIXEL;
                        }
                        break;
                    case COLLECT_PIXEL:
                        updateSensor();
                        if(isPathPlanning || (robot.intakeSensor.getVoltage() < 1.0 && isFirstTime && (System.currentTimeMillis() - firstDetect > 200) || waitTimer1.milliseconds() >= 1250)) {
                            targeth = CenterStageConstants.INIT;
                            if(!isPathPlanning) {
                                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                            }
                            if ((isPathPlanning && waitTimer1.milliseconds() >= 2000) || !drive.isBusy()) {
                                waitTimer1.reset();
                                if(pos == "MID") {
                                    drive.followTrajectorySequenceAsync(drop_first_cycle_mid);
                                }else if (pos == "LEFT") {
                                    drive.followTrajectorySequenceAsync(drop_first_cycle_left);
                                }else {
                                    drive.followTrajectorySequenceAsync(drop_first_cycle_right);
                                }
                                currentState = State.GOTO_DROP_FIRST_CYCLE;
                            }
                        }
                        break;
                    case GOTO_DROP_FIRST_CYCLE:
                        targeth = -200;
                        if( !isPathPlanning && !robot.hSwitch.isTouch()){
                            targeth = CenterStageConstants.INIT;
                            robot.hslides.resetPosition();
                            robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DEPO);
                        }
                        if ((isPathPlanning && waitTimer1.milliseconds() > 5000) || !drive.isBusy()) {
                            waitTimer1.reset();
                            currentState = State.DROP_FIRST_CYCLE_PIXEL_ONTO_BACKDROP;
                        }
                        break;
                    case DROP_FIRST_CYCLE_PIXEL_ONTO_BACKDROP:
                        /*
                        if(!isPathPlanning && !drive.isBusy() && !robot.hSwitch.isTouch()) {
                            dropPixelOntoBackDrop(waitTimer1);
                            target = CenterStageConstants.AUTO_SLIDES + 250;
                        }

                         */
                        if ((isPathPlanning && waitTimer1.milliseconds() >=5000) || waitTimer1.milliseconds() >= 2000){
                            isFirstTime = false;
                            firstDetect = Integer.MAX_VALUE;
                            if(pos == "MID") {
                                drive.followTrajectorySequenceAsync(go_get_2nd_cycle);
                            }else if (pos == "LEFT") {
                                drive.followTrajectorySequenceAsync(go_get_2nd_cycle_left);
                            }else {
                                drive.followTrajectorySequenceAsync(go_get_2nd_cycle_right);
                            }
                            currentState = State.GO_TO_2ND_CYCLE;
                        }
                        break;
                    case GO_TO_2ND_CYCLE:
                        if (isPathPlanning || !drive.isBusy()) {
                            waitTimer1.reset();
                            currentState = State.COLLECT_2ND_PIXEL;
                        }
                        break;
                    case COLLECT_2ND_PIXEL:
                        updateSensor();
                        if(!isPathPlanning && waitTimer1.milliseconds() >= 350) {
                            robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_FLOOR);
                            robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_FLOOR);
                        }
                        if(isPathPlanning || (robot.intakeSensor.getVoltage() < 1.0 && isFirstTime && (System.currentTimeMillis() - firstDetect > 200) || waitTimer1.milliseconds() >= 1250)) {
                            targeth = CenterStageConstants.INIT;
                            if(!isPathPlanning) {
                                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                            }
                            if ((isPathPlanning && waitTimer1.milliseconds() >= 2000) || !drive.isBusy()) {
                                if(pos == "MID") {
                                    drive.followTrajectorySequenceAsync(drop_2nd_cycle_mid);
                                } else if (pos == "LEFT") {
                                    drive.followTrajectorySequenceAsync(drop_2nd_cycle_left);
                                } else {
                                    drive.followTrajectorySequenceAsync(drop_2nd_cycle_right);
                                }
                                waitTimer1.reset();
                                currentState = State.DROP_2ND_CYCLE;
                            }
                        }
                        break;
                    case DROP_2ND_CYCLE:
                        targeth = -200;
                        if(!isPathPlanning && !robot.hSwitch.isTouch()){
                            targeth = CenterStageConstants.INIT;
                            robot.hslides.resetPosition();
                            waitTimer1.reset();
                            robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DEPO);
                        }

                        if (isPathPlanning || !drive.isBusy()) {
                            waitTimer1.reset();
                            currentState = State.DROP_2ND_CYCLE_PIXEL_ONTO_BACKDROP;
                        }
                    case DROP_2ND_CYCLE_PIXEL_ONTO_BACKDROP:
                        /*
                        if(!isPathPlanning && !drive.isBusy() && !robot.hSwitch.isTouch()) {
                            target = CenterStageConstants.AUTO_SLIDES + 250;
                            dropPixelFlatOntoBackdrop(waitTimer1);
                        }
                         */

                        if ((waitTimer1.milliseconds() >= 2000 && !drive.isBusy()) || (isPathPlanning && waitTimer1.milliseconds() >= 5000)){
                            if (isParkNear)
                                drive.followTrajectorySequenceAsync(go_to_park_near);
                            else if (isParkFar) drive.followTrajectorySequenceAsync(go_to_park);
                            else drive.followTrajectorySequenceAsync(go_to_park_mid);
                            isFirstTime = false;
                            waitTimer1.reset();
                            currentState = State.PARK;
                        }
                        break;
                    case PARK:
                        if (waitTimer1.milliseconds() > 500) {
                            target = CenterStageConstants.INIT;
                        }
                        if (waitTimer1.milliseconds() > 1500){
                            currentState = State.IDLE;
                        }

                        if(isParkMid){

                        }else if (isPathPlanning || !drive.isBusy()) {
                            currentState = State.IDLE;
                        }
                        break;
                    case IDLE:
                        break;
                }
                drive.update();
                if(!isPathPlanning) {
                    updateSlides();
                    updatehSlides();
                    robot.droneLauncher.setPosition(CenterStageConstants.DRONE_REST);

                    if (bruhwhyamihere == true && System.currentTimeMillis() - timestampbruhwhyamihere > 300) {
                        if (depoTurnPos == "MIDDLE") {
                            robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO);
                            robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_MIDDLE);
                        }

                        if (depoTurnPos == "LEFT_EXTREME") {
                            robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
                            robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_LEFT_EXTREME);
                        }

                        if (depoTurnPos == "RIGHT_EXTREME") {
                            robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
                            robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_RIGHT_EXTREME);
                        }

                        bruhwhyamihere = false;
                    }
                }
            }
        } catch (Exception e) {
            RobotLog.vv("Exception:", e.getMessage());
        } finally {
            robot.close();
        }
    }

    private void dropPixelOntoBackDrop(ElapsedTime waitTimer1) {
        if(waitTimer1.milliseconds() < 1000) {
            if (!isPathPlanning) {
                robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO);
                robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_MIDDLE);
            }
        }
        if(waitTimer1.milliseconds() >= 1000 && waitTimer1.milliseconds() < 1500){
            if(!isPathPlanning) {
                robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
            }
        }
        if (waitTimer1.milliseconds() >= 1500 && waitTimer1.milliseconds() < 2000) {
            target = CenterStageConstants.AUTO_SLIDES + 500;
            if(!isPathPlanning) {
                robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
            }
        }
    }
    private void dropPixelFlatOntoBackdrop(ElapsedTime waitTimer1) {
        if(waitTimer1.milliseconds() < 1000) {
            if (!isPathPlanning) {
                robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
                robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_RIGHT_EXTREME);
            }
        }
        if(waitTimer1.milliseconds() >= 1000 && waitTimer1.milliseconds() < 1500){
            if(!isPathPlanning) {
                robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
            }
        }
        if (waitTimer1.milliseconds() >= 1500 && waitTimer1.milliseconds() < 2000) {
            target = CenterStageConstants.AUTO_SLIDES + 500;
            if(!isPathPlanning) {
                robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
            }
        }
    }

    private void updateSensor(){
        if(!isPathPlanning) {
            if (robot.intakeSensor.getVoltage() < 1.0 && !isFirstTime) {
                firstDetect = System.currentTimeMillis();
                isFirstTime = true;
            }
        }
    }

    private void updateSlides() {
        //reset slide encoder if switch touched
        if (!robot.slideSwitch.isTouch()) robot.slides.resetPosition();
        if(!robot.slides.isBusy()) robot.slides.setPower(0f);

        if(target == CenterStageConstants.INIT && robot.slideSwitch.isTouch()){
            robot.slides.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            robot.slides.setPower(-1f);
        } else if (target == CenterStageConstants.INIT && !robot.slideSwitch.isTouch()){
            robot.slides.setPower(0f);
        }

        if (target != CenterStageConstants.INIT) {
            //move slides to position
            robot.slides.setTargetPosition(target);
            robot.slides.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
            robot.slides.setPower(1f);
        }
    }

    private void updatehSlides(){
        if(!robot.hslides.isBusy()) robot.hslides.setPower(0f);
        if (!robot.hSwitch.isTouch()) robot.hslides.resetPosition();

        if(targeth == CenterStageConstants.INIT && robot.hSwitch.isTouch()){
            robot.hslides.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            robot.hslides.setPower(-1f);
        } else if (targeth == CenterStageConstants.INIT && !robot.hSwitch.isTouch()){
            robot.hslides.setPower(0f);
        }

        if (targeth != CenterStageConstants.INIT) {
            //move slides to position
            robot.hslides.setTargetPosition(targeth);
            robot.hslides.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
            robot.hslides.setPower(1f);
        }

    }
}
