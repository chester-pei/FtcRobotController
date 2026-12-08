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
    private final Flywheel flywheel;
    private final Intake intake;
    private final ShotSequence shot;
    private final PinpointLocalization localization;
    private final ShotRpmLookup rpmLookup = new ShotRpmLookup(
            Config.FLYWHEEL_RPM_BY_DISTANCE_INCHES, Config.FLYWHEEL_MAX_RPM);

    private Aim.Target aimTarget = Aim.INVALID;
    private double plannedShotRpm = Double.NaN;
    private boolean gateTestStarted;
    private boolean gateOpenTestRequested;
    private boolean stopped;

    public Robot(HardwareMap hardwareMap) {
        this(hardwareMap, true);
    }

    public Robot(HardwareMap hardwareMap, boolean initializeFieldPose) {
        hardware = new Hardware(hardwareMap);
        drive = new Drive(hardware);
        turret = new Turret(hardware.turret, hardware.turretSecondary);
        gate = new Gate(hardware.gate);
        flywheel = new Flywheel(hardware.flywheelPrimary, hardware.flywheelSecondary);
        intake = new Intake(hardware.intakePrimary, hardware.intakeSecondary);
        shot = new ShotSequence(intake, gate, flywheel);
        localization = new PinpointLocalization(hardwareMap, Config.PINPOINT_NAME,
                Config.X_POD_OFFSET_MM, Config.Y_POD_OFFSET_MM, Config.POD_TICKS_PER_MM,
                Config.X_POD_DIRECTION, Config.Y_POD_DIRECTION, Config.startPose(), initializeFieldPose);
    }

    public void beginMatch() {
        localization.finishMatchInitialization();
        updateAim();
        shot.start();
        turret.startMatch();
        drive.start();
    }

    public void updateLocalization() {
        localization.update();
        updateAim();
    }

    private void updateAim() {
        aimTarget = Aim.solve(localization.pose(),
                Config.TARGET_X_INCHES, Config.TARGET_Y_INCHES,
                Config.TURRET_FORWARD_INCHES, Config.TURRET_LEFT_INCHES);

        if (!rpmLookup.isEnabled()) {
            plannedShotRpm = Config.FLYWHEEL_MATCH_RPM;
            return;
        }

        double nextRpm = rpmLookup.rpmForDistance(aimTarget.distanceInches);
        double tolerance = Config.FLYWHEEL_READY_TOLERANCE_RPM;
        double deadbandRpm = Double.isFinite(tolerance) && tolerance > 0 ? tolerance / 2 : 0;
        // 滤掉轻微定位波动，避免因为微小转速变化不停重置到速计时。
        if (!Double.isFinite(nextRpm) || !Double.isFinite(plannedShotRpm)
                || Math.abs(nextRpm - plannedShotRpm) > deadbandRpm) {
            plannedShotRpm = nextRpm;
        }
    }

    public void updateMatch(double forward, double left, double counterclockwise,
                            boolean toggleFrontLock, boolean shootPressed, boolean intakeHeld) {
        // 同一轮先读 Pinpoint，再用同一目标更新炮台和发射状态。
        updateLocalization();
        drive.drive(forward, left, counterclockwise);
        turret.updateMatch(toggleFrontLock, aimTarget.degrees);
        shot.update(shootPressed, intakeHeld, plannedShotRpm, aimTarget, turret.aimState());
    }

    public void runTuning(Config.TuningTest test) {
        switch (test) {
            case TURRET_PRIMARY_CENTER:
                turret.tuneSingleCenter(false);
                break;
            case TURRET_SECONDARY_CENTER:
                turret.tuneSingleCenter(true);
                break;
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
            case GATE_OPEN:
                if (!gateTestStarted) {
                    gateTestStarted = true;
                    if (gate.canRelease()) {
                        gateOpenTestRequested = true;
                    }
                    gate.open();
                }
                break;
            case FLYWHEEL:
                flywheel.setTestPower(Config.FLYWHEEL_TEST_POWER);
                flywheel.update();
                break;
            case FLYWHEEL_PIDF:
                flywheel.setTargetRpm(Config.FLYWHEEL_TEST_RPM);
                flywheel.update();
                break;
            case NONE:
            case PINPOINT:
                // 定位测试使用本轮已经更新的位姿。
                break;
        }
    }

    public void observeFlywheel() {
        flywheel.update();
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
        telemetry.addData("炮台自动目标角 / 下发轴角 (°)", "%.1f / %.1f",
                aimTarget.degrees, turret.commandedDegrees());
        telemetry.addData("炮台到目标距离 (in)", "%.1f", aimTarget.distanceInches);
        telemetry.addData("炮台主 / 辅舵机下发值", "%.4f / %.4f", turret.primaryPosition(), turret.secondaryPosition());
        telemetry.addData("炮台右/左限位 (°)", "%.1f / %.1f",
                Config.TURRET_RIGHT_DEGREES, Config.TURRET_LEFT_DEGREES);
        telemetry.addData("炮台轴角变化率 (°/s)", "%.1f", Config.TURRET_DEGREES_PER_SECOND);
        flywheel.addTelemetry(telemetry);
        telemetry.addData("飞轮转速配置", rpmLookup.status());
        telemetry.addData("计划发射转速 (RPM)", "%.0f", plannedShotRpm);
        telemetry.addData("飞轮固定预热/测试/上限 (RPM)", "%.0f / %.0f / %.0f",
                Config.FLYWHEEL_PREHEAT_RPM, Config.FLYWHEEL_TEST_RPM, Config.FLYWHEEL_MAX_RPM);
        intake.addTelemetry(telemetry);
        shot.addTelemetry(telemetry);
        telemetry.addData("Gate", gate.status());
        telemetry.addData("Gate 挡球/放球/下发", "%.4f / %.4f / %.4f",
                Config.GATE_BLOCK_POSITION, Config.GATE_OPEN_POSITION, gate.commandedPosition());
    }

    public void stop() {
        if (stopped) {
            return;
        }
        stopped = true;
        drive.stop();
        shot.stop();
        if (gateOpenTestRequested) {
            gate.block();
        }
        flywheel.stop();
        intake.stop();
    }
}
