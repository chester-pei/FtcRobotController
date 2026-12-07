package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;

@TeleOp(name = "BIOBUZZ TeleOp", group = "BIOBUZZ")
public final class CompetitionTeleOp extends OpMode {
    private Robot robot;
    private boolean previousFrontLockButton;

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
        // 开赛前一直按住右肩键时，先松开，再按下才会切换。
        previousFrontLockButton = gamepad1.right_bumper;
        robot.beginMatch();
    }

    @Override
    public void loop() {
        boolean frontLockButton = gamepad1.right_bumper;
        boolean toggleFrontLock = frontLockButton && !previousFrontLockButton;
        previousFrontLockButton = frontLockButton;

        robot.updateLocalization();
        // 底盘接口的正方向依次为前、左、逆时针。
        robot.drive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        robot.updateMatchTurret(toggleFrontLock);
        showStatus();
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.stop();
        }
    }

    private void showStatus() {
        telemetry.addData("Gamepad 1", "Left stick: drive | Right stick: turn | RB: auto/front lock");
        robot.addTelemetry(telemetry);
        telemetry.update();
    }
}
