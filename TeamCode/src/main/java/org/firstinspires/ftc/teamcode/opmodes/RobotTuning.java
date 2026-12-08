package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Config;
import org.firstinspires.ftc.teamcode.Robot;

@TeleOp(name = "Robot Tuning", group = "BIOBUZZ")
public final class RobotTuning extends OpMode {
    private Robot robot;
    private Runnable testLoop;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, false);
        telemetry.addAction(this::collectStatus);
        init_loop();
    }

    @Override
    public void init_loop() {
        refreshStatus();
    }

    @Override
    public void start() {
        testLoop = robot.beginTuning(Config.TUNING_TEST);
    }

    @Override
    public void loop() {
        testLoop.run();
        refreshStatus();
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.stop();
        }
    }

    private void refreshStatus() {
        robot.updateLocalization();
        telemetry.update();
    }

    private void collectStatus() {
        telemetry.clear();
        telemetry.addData("调试项目 (Config.TUNING_TEST)", Config.TUNING_TEST);
        robot.addTelemetry(telemetry);
    }
}
