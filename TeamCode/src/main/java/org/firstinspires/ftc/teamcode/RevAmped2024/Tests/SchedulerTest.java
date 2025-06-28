package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDRevAmpedOpMode;

import java.util.jar.Attributes;

import revAmped.components.CommandScheduler.Delay;

@Disabled
@TeleOp(name = "SchedulerTest", group = "test")
public class SchedulerTest extends ITDRevAmpedOpMode {
    private Delay one;
    private Delay two;
    private int var = 0;

    @Override
    public void RevAmpedInit() {
        one = new Delay(5000, () -> var++);
        two = new Delay(5000, () -> var+=2);
    }

    @Override
    public void RevAmpedInitLoop() {
        telemetry.addData("var",var);
        telemetry.addData("size",scheduler.delays.getDelays().size());
        telemetry.update();
    }

    @Override
    public void update() {

    }

    @Override
    public void RevAmpedLoop() {
        telemetry.addData("done",one.isCompleted());
        telemetry.addData("done2",two.isCompleted());
        telemetry.addData("size",scheduler.delays.getDelays().size());
        telemetry.addData("var",var);
        scheduler.delays.getDelays().forEach(d -> telemetry.addData("delay",d.isCompleted()));
        telemetry.update();
    }

    @Override
    public void RevAmpedStart() {
        scheduler.add(one);
        scheduler.add(one);
        scheduler.add(one);
        scheduler.add(new Delay(5000, () -> var++));
        scheduler.add(one);
        scheduler.add(two);
        scheduler.add(two);
        scheduler.add(two);
        scheduler.add(new Delay(5000, () -> var+=2));
        scheduler.add(two);
    }

    @Override
    public RobotRevampedITD.OpModeType getOpModeType() {
        return null;
    }
}
