package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Config;
import org.firstinspires.ftc.teamcode.Robot;

@TeleOp(name = "Robot Tuning", group = "BIOBUZZ")
public final class RobotTuning extends OpMode {
    private Robot robot;
    private Config.TuningTest test;

    @Override
    public void init() {
        test = Config.TUNING_TEST;
        robot = new Robot(hardwareMap, false);
        init_loop();
    }

    @Override
    public void init_loop() {
        robot.updateLocalization();
        showStatus("Press START to run the selected test");
    }

    @Override
    public void start() {
        if (test == Config.TuningTest.PINPOINT) {
            robot = new Robot(hardwareMap);
        }
    }

    @Override
    public void loop() {
        // START 后才调用测试；参数和测试项目都在 Config 中设定。
        robot.updateLocalization();
        robot.runTuning(test);
        showStatus("Running selected test");
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.stop();
        }
    }

    private void showStatus(String phase) {
        telemetry.addData("Tuning test (Config.TUNING_TEST)", test);
        telemetry.addData("Tuning phase", phase);
        robot.addTelemetry(telemetry);
        telemetry.update();
    }
}
