package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Robot;

@Autonomous(name = "BIOBUZZ Auto", group = "BIOBUZZ", preselectTeleOp = "BIOBUZZ TeleOp AUTO")
public final class CompetitionAuto extends OpMode {
    private Robot robot;

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        init_loop();
    }

    @Override
    public void init_loop() {
        robot.updateLocalization();
        showStatus();
    }

    @Override
    public void start() {
        robot.beginAuto();
    }

    @Override
    public void loop() {
        robot.updateAuto();
        showStatus();
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.stop();
        }
    }

    private void showStatus() {
        robot.addTelemetry(telemetry);
        telemetry.update();
    }
}
