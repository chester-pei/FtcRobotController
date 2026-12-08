package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;

@TeleOp(name = "BIOBUZZ TeleOp", group = "BIOBUZZ")
public class CompetitionTeleOp extends OpMode {
    private static final float TRIGGER_THRESHOLD = 0.5f;

    private Robot robot;
    private boolean previousFrontLockButton;
    private boolean previousPreheatButton;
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
        // 切换、预热和发射按下沿触发。START 前按住时，须先松开再按。
        previousFrontLockButton = gamepad1.circle;
        previousPreheatButton = gamepad1.cross;
        previousShootButton = gamepad1.right_trigger >= TRIGGER_THRESHOLD;
        previousScoopButton = gamepad1.square;
        robot.beginMatch();
    }

    @Override
    public void loop() {
        boolean frontLockButton = gamepad1.circle;
        boolean toggleFrontLock = frontLockButton && !previousFrontLockButton;
        previousFrontLockButton = frontLockButton;
        boolean preheatButton = gamepad1.cross;
        boolean preheatPressedEdge = preheatButton && !previousPreheatButton;
        previousPreheatButton = preheatButton;
        boolean shootButton = gamepad1.right_trigger >= TRIGGER_THRESHOLD;
        boolean shootPressedEdge = shootButton && !previousShootButton;
        previousShootButton = shootButton;
        boolean scoopButton = gamepad1.square;
        boolean toggleScoop = scoopButton && !previousScoopButton;
        previousScoopButton = scoopButton;
        // 底盘接口的正方向依次为前、左、逆时针。
        robot.updateMatch(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x,
                toggleFrontLock, preheatPressedEdge, shootPressedEdge,
                gamepad1.left_trigger >= TRIGGER_THRESHOLD, toggleScoop);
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
        telemetry.addData("PS5 手柄 1", "左摇杆平移 · 右摇杆转向 · ○ 自动瞄准／回正锁定");
        telemetry.addData("机构按键", "× 预热 · R2 发射 · 按住 L2 收球 · □ Scoop");
        robot.addTelemetry(telemetry);
    }
}
