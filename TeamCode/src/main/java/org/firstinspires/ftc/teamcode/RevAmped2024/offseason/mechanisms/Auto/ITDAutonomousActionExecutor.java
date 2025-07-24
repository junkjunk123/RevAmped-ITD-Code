package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Auto;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Robot;

import revAmped.components.Architecture.AutonomousActionExecutor;
import revAmped.components.Architecture.FollowerManager;

public abstract class ITDAutonomousActionExecutor extends AutonomousActionExecutor {
    public static ITDAutonomousParameters parameters;

    public static class ITDAutonomousParameters {
        private Robot robot;
        private FollowerManager followerManager;

        public ITDAutonomousParameters(Robot robot, FollowerManager follower) {
            this.robot = robot;
            this.followerManager = follower;
        }

        public FollowerManager getFollowerManager() {
            return followerManager;
        }

        public Robot getRobot() {
            return robot;
        }
    }

    public ITDAutonomousActionExecutor(ITDAutonomousParameters parameters) {
        super();
        ITDAutonomousActionExecutor.parameters = parameters;
        ITDSpecAutonomousMethods.initialize();
    }
}
