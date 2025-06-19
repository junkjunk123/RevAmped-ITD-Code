package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.Paths;

import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.PathChain;

import java.util.ArrayList;

public interface UACAutoPaths {
    Pose startingPose = new Pose();
    ArrayList<PathChain> pathChains = new ArrayList<>();
}
