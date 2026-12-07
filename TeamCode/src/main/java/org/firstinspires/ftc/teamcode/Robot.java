package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** 管理模块和控制循环；舵机和电机由对应子系统统一写入。 */
public final class Robot {
    private final Hardware hardware;
    private final Drive drive;
    private final Turret turret;
    private final Gate gate;
    private final PinpointLocalization localization;

    private double targetDegrees = Double.NaN;
    private boolean gateTestStarted;
    private boolean stopped;

    public Robot(HardwareMap hardwareMap) {
        this(hardwareMap, true);
    }

    public Robot(HardwareMap hardwareMap, boolean initializeFieldPose) {
        hardware = new Hardware(hardwareMap);
        drive = new Drive(hardware);
        turret = new Turret(hardware.turret);
        gate = new Gate(hardware.gate);
        localization = new PinpointLocalization(hardwareMap, Config.PINPOINT_NAME,
                Config.X_POD_OFFSET_MM, Config.Y_POD_OFFSET_MM, Config.POD_TICKS_PER_MM,
                Config.X_POD_DIRECTION, Config.Y_POD_DIRECTION, Config.startPose(), initializeFieldPose);
    }

    public void beginMatch() {
        localization.finishMatchInitialization();
        gate.block();
        turret.startMatch();
        drive.start();
    }

    public void updateLocalization() {
        localization.update();
        targetDegrees = Aim.targetDegrees(localization.pose(),
                Config.TARGET_X_INCHES, Config.TARGET_Y_INCHES,
                Config.TURRET_FORWARD_INCHES, Config.TURRET_LEFT_INCHES);
    }

    public void drive(double forward, double left, double counterclockwise) {
        drive.drive(forward, left, counterclockwise);
    }

    public void updateMatchTurret(boolean toggleFrontLock) {
        turret.updateMatch(toggleFrontLock, targetDegrees);
    }

    public void runTuning(Config.TuningTest test) {
        switch (test) {
            case TURRET_CENTER:
                turret.tuneCenter();
                break;
            case TURRET_MIN:
                turret.tuneLimit(false);
                break;
            case TURRET_MAX:
                turret.tuneLimit(true);
                break;
            case GATE_BLOCK:
                if (!gateTestStarted) {
                    gateTestStarted = true;
                    gate.block();
                }
                break;
            case NONE:
            case PINPOINT:
                // 定位测试使用本轮已经更新的位姿。
                break;
        }
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("硬件", hardware.status());
        telemetry.addData("底盘", drive.status());
        telemetry.addData("Pinpoint", localization.status());
        Pose2D pose = localization.pose();
        if (pose != null) {
            telemetry.addData("位姿 X/Y/航向 (in/°)", "%.2f / %.2f / %.1f",
                    pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH),
                    pose.getHeading(AngleUnit.DEGREES));
        }
        telemetry.addData("开局 X/Y/航向 (in/°)", "%.2f / %.2f / %.1f",
                Config.START_X_INCHES, Config.START_Y_INCHES, Config.START_HEADING_DEGREES);
        telemetry.addData("目标 X/Y (in)", "%.2f / %.2f", Config.TARGET_X_INCHES, Config.TARGET_Y_INCHES);
        telemetry.addData("炮台转轴 前/左 (in)", "%.2f / %.2f",
                Config.TURRET_FORWARD_INCHES, Config.TURRET_LEFT_INCHES);
        telemetry.addData("炮台", turret.status());
        telemetry.addData("炮台目标角 (°)", "%.1f", targetDegrees);
        telemetry.addData("炮台舵机下发值", "%.4f", turret.commandedPosition());
        telemetry.addData("炮台右/中/左舵机标定", "%.4f / %.4f / %.4f",
                Config.TURRET_RIGHT_POSITION, Config.TURRET_CENTER_POSITION, Config.TURRET_LEFT_POSITION);
        telemetry.addData("炮台右/左限位 (°)", "%.1f / %.1f",
                Config.TURRET_RIGHT_DEGREES, Config.TURRET_LEFT_DEGREES);
        telemetry.addData("炮台指令变化率 (/s)", "%.3f", Config.TURRET_POSITION_PER_SECOND);
        telemetry.addData("Gate", gate.status());
        telemetry.addData("挡球设置 / 下发", "%.4f / %.4f",
                Config.GATE_BLOCK_POSITION, gate.commandedPosition());
    }

    public void stop() {
        if (stopped) {
            return;
        }
        stopped = true;
        drive.stop();
        // OpMode 结束后保留最后一条舵机指令，不在 Stop 阶段触发新动作。
    }
}
