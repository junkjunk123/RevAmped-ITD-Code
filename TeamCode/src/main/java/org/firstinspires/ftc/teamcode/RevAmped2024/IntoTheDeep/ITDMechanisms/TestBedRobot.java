package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam.ITDWebcam;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;

import revAmped.components.Hardware.HwSlide;

public class TestBedRobot {
    public final Follower follower;
    //public final ITDWebcam webcam;
    //public final HwSlide hslides;

    public TestBedRobot(OpMode op) {
        follower = new Follower(op.hardwareMap);
        //webcam = new ITDWebcam()
    }
}