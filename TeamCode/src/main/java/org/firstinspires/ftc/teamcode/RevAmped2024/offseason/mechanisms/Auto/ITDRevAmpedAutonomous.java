package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Auto;
import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.ITDRevAmpedOpMode;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;
import java.util.List;

import revAmped.components.Architecture.AutonomousActionExecutor;
import revAmped.components.Architecture.AutonomousEnumeratedAction;
import revAmped.components.Architecture.FollowerManager;
import revAmped.components.Architecture.PathSupplier;

public abstract class ITDRevAmpedAutonomous extends ITDRevAmpedOpMode {
    protected Robot robot;
    private Follower follower;
    private FollowerManager followerManager;
    private ITDAutonomousActionExecutor aee;
    protected PathSupplier paths;
    protected List<AutonomousEnumeratedAction> autoActions;

    public abstract void setPaths();
    public abstract void buildAutoActions();
    public abstract void setRobot();

    public Robot.OpModeType getOpModeType() {
        if (robot == null) setRobot();
        return robot.getOpModeType();
    }

    public void RevAmpedInit() {
        setRobot();
        setPaths();
        follower = new Follower(hardwareMap, FConstants.class, LConstants.class);

        followerManager = new FollowerManager(follower) {
            @Override
            public PathSupplier pathSupplier() {
                return paths;
            }
        };

        ITDAutonomousActionExecutor.ITDAutonomousParameters parameters = new ITDAutonomousActionExecutor.ITDAutonomousParameters(robot, followerManager);

        aee = new ITDAutonomousActionExecutor(parameters) {
            @Override
            public void buildActions() {
                actions = autoActions;
            }
        };
        buildAutoActions();
        aee.build();
    }

    @Override
    public void RevAmpedLoop() {
        if (aee.update()) {
            setNextState();
        }
    }

    @Override
    public void update() {
        telemetry.update();
        robot.update();
        followerManager.update();
    }

    @Override
    public void RevAmpedStart() {
        setAutoState(0);
        AutonomousActionExecutor.overallTimer.reset();
    }

    @Override
    public void RevAmpedStop() {
        scheduler.clear();
    }

    private void setAutoState(int autoState) {
        scheduler.clear();
        followerManager.followPath(autoState);
        aee.setAutoState(autoState);
    }

    private void setNextState() {
        int current = AutonomousActionExecutor.getAutoState();
        int next = aee.getAutoStateAction(current).nextStateGenerator().nextState(current);
        setAutoState(next);
    }
}
