package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;

@TeleOp(name = "BIOBUZZ TeleOp", group = "BIOBUZZ")
public class CompetitionTeleOp extends OpMode {
    private Robot robot;
    private boolean previousFrontLockButton;
    private boolean previousShootButton;
    private boolean previousScoopButton;

    @Override
    public void init() {
        robot = useAutoHandoff() ? Robot.continueAfterAuto(hardwareMap) : new Robot(hardwareMap);
        // 只在 SDK 准备刷新驾驶站时生成整屏遥测。
        telemetry.addAction(this::collectStatus);
        init_loop();
    }

    protected boolean useAutoHandoff() {
        return false;
    }

    @Override
    public void init_loop() {
        robot.updateLocalization();
        telemetry.update();
    }

    @Override
    public void start() {
        // 开赛前一直按住右肩键时，先松开，再按下才会切换。
        previousFrontLockButton = gamepad1.right_bumper;
        // A 和 X 使用按下沿，START 前已经按住的键不触发。
        previousShootButton = gamepad1.a;
        previousScoopButton = gamepad1.x;
        robot.beginMatch();
    }

    @Override
    public void loop() {
        boolean frontLockButton = gamepad1.right_bumper;
        boolean toggleFrontLock = frontLockButton && !previousFrontLockButton;
        previousFrontLockButton = frontLockButton;
        boolean shootButton = gamepad1.a;
        boolean shootPressedEdge = shootButton && !previousShootButton;
        previousShootButton = shootButton;
        boolean scoopButton = gamepad1.x;
        boolean toggleScoop = scoopButton && !previousScoopButton;
        previousScoopButton = scoopButton;
        // 底盘接口的正方向依次为前、左、逆时针。
        robot.updateMatch(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x,
                toggleFrontLock, shootPressedEdge, gamepad1.left_bumper, toggleScoop);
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
        telemetry.addData("Gamepad 1", "Left stick: drive | Right stick: turn | RB: auto/front lock");
        telemetry.addData("Gamepad 1 mechanisms", "A: spin up and shoot | Hold LB: intake | X: Scoop");
        robot.addTelemetry(telemetry);
    }
}
