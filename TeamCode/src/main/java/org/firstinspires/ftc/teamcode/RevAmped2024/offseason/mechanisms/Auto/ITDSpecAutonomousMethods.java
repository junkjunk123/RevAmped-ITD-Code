package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Auto;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Robot;

import java.util.function.Consumer;

import revAmped.components.Architecture.AEABuilder;
import revAmped.components.Architecture.AutonomousEnumeratedAction;
import revAmped.components.Architecture.FollowerManager;
import revAmped.components.CommandScheduler.Scheduler;
import revAmped.components.Misc.Globals;

public class ITDSpecAutonomousMethods {
    public static Robot robot;
    public static FollowerManager followerManager;
    public static Scheduler scheduler;
    public static Telemetry telemetry;
    public static ElapsedTime overallTimer;
    public static ElapsedTime driveTimer;

    public static void initialize() {
        robot = ITDAutonomousActionExecutor.parameters.getRobot();
        scheduler = Scheduler.getInstance();
        followerManager = ITDAutonomousActionExecutor.parameters.getFollowerManager();
        telemetry = Globals.telemetry;
        driveTimer = ITDAutonomousActionExecutor.preloadDriveTimer;
        overallTimer = ITDAutonomousActionExecutor.overallTimer;
    }

    //fill this in
    public static AutonomousEnumeratedAction generateInitialSpecDepo() {
        return AEABuilder.createAction(() -> {}, Runnable::run, followerManager.follower::isBusy);
    }
}
