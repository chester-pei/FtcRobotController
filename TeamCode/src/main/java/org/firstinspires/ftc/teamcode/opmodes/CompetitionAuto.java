package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Config;
import org.firstinspires.ftc.teamcode.Robot;

@Autonomous(name = "BIOBUZZ Auto", group = "BIOBUZZ", preselectTeleOp = "BIOBUZZ TeleOp AUTO")
public class CompetitionAuto extends OpMode {
    private Robot robot;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, opening());
        // 只在 SDK 准备刷新驾驶站时生成整屏遥测。
        telemetry.addAction(this::collectStatus);
        init_loop();
    }

    protected Config.Opening opening() {
        return Config.Opening.A;
    }

    @Override
    public void init_loop() {
        robot.updateLocalization();
        telemetry.update();
    }

    @Override
    public void start() {
        robot.beginAuto();
    }

    @Override
    public void loop() {
        robot.updateAuto();
        telemetry.update();
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.stop();
        }
    }

    private void collectStatus() {
        telemetry.clear();
        robot.addTelemetry(telemetry);
    }
}
