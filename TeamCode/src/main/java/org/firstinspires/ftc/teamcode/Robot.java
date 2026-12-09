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
    private final Scoop scoop;
    private final Flywheel flywheel;
    private final Intake intake;
    private final ShotSequence shot;
    private final PinpointLocalization localization;
    private final ShotRpmLookup rpmLookup = new ShotRpmLookup(
            Config.FLYWHEEL_RPM_BY_DISTANCE_INCHES, Config.FLYWHEEL_MAX_RPM);

    private final Config.Opening opening;
    private final Pose2D configuredStartPose;
    private final TargetSelector targetSelector;
    private final FieldVelocity fieldVelocity = new FieldVelocity();
    private final ControlLoopTiming controlLoopTiming = new ControlLoopTiming();
    private final boolean runAndShootConfigured = Config.RUN_AND_SHOOT_GATE_TO_RELEASE_MS > 0
            && Config.RUN_AND_SHOOT_FLIGHT_MS > 0;

    private TargetSelector.Point aimPoint;
    private final Aim.Target aimTarget = new Aim.Target();
    private AutoRoute autoRoute;
    private double plannedShotRpm = Double.NaN;
    private boolean gateOpenTestRequested;
    private boolean fieldCentricDrive;
    private boolean stopped;

    public Robot(HardwareMap hardwareMap) {
        this(hardwareMap, true);
    }

    public Robot(HardwareMap hardwareMap, Config.Opening opening) {
        this(hardwareMap, PinpointLocalization.Startup.FIXED_START, opening);
    }

    public Robot(HardwareMap hardwareMap, boolean initializeFieldPose) {
        this(hardwareMap, initializeFieldPose ? PinpointLocalization.Startup.FIXED_START
                : PinpointLocalization.Startup.READ_ONLY, Config.Opening.A);
    }

    public static Robot continueAfterAuto(HardwareMap hardwareMap) {
        return new Robot(hardwareMap, PinpointLocalization.Startup.AUTO_HANDOFF, Config.Opening.A);
    }

    private Robot(HardwareMap hardwareMap, PinpointLocalization.Startup startup, Config.Opening opening) {
        hardware = new Hardware(hardwareMap);
        drive = new Drive(hardware);
        turret = new Turret(hardware.turret, hardware.turretSecondary);
        gate = new Gate(hardware.gate);
        scoop = new Scoop(hardware.scoop);
        flywheel = new Flywheel(hardware.flywheelPrimary, hardware.flywheelSecondary);
        intake = new Intake(hardware.intakePrimary, hardware.intakeSecondary);
        shot = new ShotSequence(intake, gate, flywheel);
        localization = new PinpointLocalization(hardwareMap, Config.PINPOINT_NAME,
                Config.X_POD_OFFSET_MM, Config.Y_POD_OFFSET_MM, Config.POD_TICKS_PER_MM,
                Config.X_POD_DIRECTION, Config.Y_POD_DIRECTION, opening, startup);
        this.opening = localization.opening();
        configuredStartPose = this.opening.startPose();
        targetSelector = new TargetSelector(this.opening.initialTarget());
    }

    public void beginMatch() {
        localization.finishMatchInitialization();
        targetSelector.reset();
        shot.start();
        turret.startMatch();
        scoop.startMatch();
        drive.start();
    }

    public void updateLocalization() {
        localization.update();
        Pose2D pose = localization.pose();
        aimPoint = targetSelector.update(pose, shot.isAimPointLocked());
        solveAim(pose, 0, 0);
    }

    private void solveAim(Pose2D pose, double leadX, double leadY) {
        if (aimPoint == null) {
            aimTarget.invalidate();
        } else {
            Aim.solve(aimTarget, pose, aimPoint.x, aimPoint.y,
                    Config.TURRET_FORWARD_INCHES, Config.TURRET_LEFT_INCHES, leadX, leadY);
        }

        plannedShotRpm = rpmLookup.isEnabled() ? rpmLookup.rpmForDistance(aimTarget.rpmDistanceInches)
                : Config.FLYWHEEL_MATCH_RPM;
    }

    public void toggleFieldCentricDrive() {
        fieldCentricDrive = !fieldCentricDrive;
    }

    public void updateMatch(double forward, double left, double counterclockwise,
                            boolean toggleFrontLock, boolean stopPreheatPressed, boolean shootPressed,
                            boolean intakeHeld, boolean toggleScoop) {
        long startedNanos = System.nanoTime();
        // 车身方向驾驶可以直接写入四轮，Pinpoint 读取留给后续计算。
        if (!fieldCentricDrive) {
            drive.drive(forward, left, counterclockwise);
        }
        localization.update();
        Pose2D pose = localization.pose();
        long poseReadNanos = System.nanoTime();
        if (fieldCentricDrive) {
            if (pose == null) {
                drive.drive(forward, left, counterclockwise);
            } else {
                drive.driveFieldRelative(forward, left, counterclockwise, pose.getHeading(AngleUnit.RADIANS));
            }
        }
        fieldVelocity.update(pose, poseReadNanos);
        aimPoint = targetSelector.update(pose, shot.isAimPointLocked());
        if (runAndShootConfigured && fieldVelocity.isAvailable()) {
            // 这轮位姿、速度和预计出球时间采用同一个采样时刻。
            double leadSeconds = shot.secondsUntilEstimatedRelease(poseReadNanos)
                    + Config.RUN_AND_SHOOT_FLIGHT_MS / 1_000.0;
            solveAim(pose, fieldVelocity.x() * leadSeconds, fieldVelocity.y() * leadSeconds);
        } else {
            solveAim(pose, 0, 0);
        }
        try {
            turret.updateMatch(toggleFrontLock, aimTarget.degrees);
        } catch (RuntimeException failure) {
            shot.handleOutputFailure(failure);
            throw failure;
        }
        shot.setTimingFrame(fieldVelocity, aimTarget.degrees, turret.commandedDegrees());
        shot.update(stopPreheatPressed, shootPressed, intakeHeld, plannedShotRpm, aimTarget, turret.aimState());
        if (toggleScoop) {
            scoop.toggle();
        }
        controlLoopTiming.record(startedNanos, System.nanoTime());
    }

    public void beginAuto() {
        localization.finishMatchInitialization();
        drive.start();
        autoRoute = new AutoRoute(opening.autoWaypoints());
    }

    public void updateAuto() {
        long startedNanos = System.nanoTime();
        localization.update();
        Pose2D pose = localization.pose();
        aimPoint = targetSelector.update(pose, false);
        AutoRoute.Command command = autoRoute.update(pose);
        drive.drive(command.forward, command.left, command.turn);
        controlLoopTiming.record(startedNanos, System.nanoTime());
    }

    public Runnable beginTuning(Config.TuningTest test) {
        switch (test) {
            case TURRET_PRIMARY_CENTER:
            case TURRET_SECONDARY_CENTER:
            case TURRET_CENTER:
                turret.runTuning(test);
                break;
            case TURRET_MIN:
            case TURRET_MAX:
                turret.runTuning(test);
                return () -> turret.runTuning(test);
            case GATE_BLOCK:
                gate.block();
                break;
            case GATE_OPEN:
                gateOpenTestRequested = gate.canRelease();
                gate.open();
                break;
            case SCOOP_RETRACT:
                scoop.command(false);
                break;
            case SCOOP_DEPLOY:
                scoop.command(true);
                break;
            case FLYWHEEL_PIDF:
                flywheel.setTargetRpm(Config.FLYWHEEL_TEST_RPM);
                return flywheel::update;
            case NONE:
                return flywheel::update;
        }
        return () -> {};
    }

    public void addTelemetry(Telemetry telemetry) {
        controlLoopTiming.addTelemetry(telemetry);
        Pose2D pose = localization.pose();
        if (autoRoute != null) {
            // AUTO 已在控制循环选靶。遥测只计算该目标的瞄准预览。
            solveAim(pose, 0, 0);
            telemetry.addData("AUTO 路线", autoRoute.status());
        }
        telemetry.addData("硬件", hardware.status());
        telemetry.addData("底盘", drive.status());
        telemetry.addData("Pinpoint", localization.status());
        telemetry.addData("驾驶坐标", fieldCentricDrive
                ? (pose == null ? "车身方向（等待场地位姿）" : "场地方向") : "车身方向");
        if (pose != null) {
            telemetry.addData("位姿 X/Y/航向 (in/°)", "%.2f / %.2f / %.1f",
                    pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH),
                    pose.getHeading(AngleUnit.DEGREES));
        }
        telemetry.addData("开局方案", opening);
        telemetry.addData("配置起点 X/Y/航向 (in/°)", "%.2f / %.2f / %.1f",
                configuredStartPose.getX(DistanceUnit.INCH), configuredStartPose.getY(DistanceUnit.INCH),
                configuredStartPose.getHeading(AngleUnit.DEGREES));
        telemetry.addData("瞄准点", targetSelector.status() + (shot.isAimPointLocked() ? " · 本次锁定" : ""));
        if (aimPoint != null) {
            telemetry.addData("目标 X/Y (in)", "%.2f / %.2f", aimPoint.x, aimPoint.y);
        }
        telemetry.addData("炮台转轴 前/左 (in)", "%.2f / %.2f",
                Config.TURRET_FORWARD_INCHES, Config.TURRET_LEFT_INCHES);
        telemetry.addData("炮台", turret.status());
        telemetry.addData("炮台自动目标角 / 下发轴角 (°)", "%.1f / %.1f",
                aimTarget.degrees, turret.commandedDegrees());
        telemetry.addData("炮台到目标距离 (in)", "%.1f", aimTarget.distanceInches);
        telemetry.addData("场地速度 X/Y (in/s)", "%.1f / %.1f", fieldVelocity.x(), fieldVelocity.y());
        if (runAndShootConfigured && fieldVelocity.isAvailable()) {
            telemetry.addData("跑打转速查表距离 (in)", "%.1f", aimTarget.rpmDistanceInches);
        } else {
            telemetry.addData("跑打补偿", runAndShootConfigured ? "等待有效速度" : "待标定开门至出球时间和飞行时间");
        }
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
        scoop.addTelemetry(telemetry);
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
        if (autoRoute != null) {
            localization.update();
            localization.recordAutoHandoff();
        }
    }
}
