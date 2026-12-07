package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;

@TeleOp(name = "BIOBUZZ Debug", group = "BIOBUZZ")
public final class RobotDebug extends OpMode {
    private Robot robot;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, false);
        showStatus();
    }

    @Override
    public void init_loop() {
        showStatus();
    }

    @Override
    public void loop() {
        showStatus();
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.stop();
        }
    }

    private void showStatus() {
        // 只更新定位和遥测，机构保持无操作状态。
        robot.updateLocalization();
        robot.observeFlywheel();
        robot.addTelemetry(telemetry);
        telemetry.update();
    }
}
