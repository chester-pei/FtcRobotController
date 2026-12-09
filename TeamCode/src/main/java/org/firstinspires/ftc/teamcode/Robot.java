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

    private TargetSelector.Point aimPoint;
    private Aim.Target aimTarget = Aim.INVALID;
    private AutoRoute autoRoute;
    private double plannedShotRpm = Double.NaN;
    private boolean gateOpenTestRequested;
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
        updateAim();
    }

    private void updateAim() {
        aimPoint = targetSelector.update(localization.pose(), shot.isAimPointLocked());
        aimTarget = aimPoint == null ? Aim.INVALID : Aim.solve(localization.pose(), aimPoint.x, aimPoint.y,
                Config.TURRET_FORWARD_INCHES, Config.TURRET_LEFT_INCHES);

        plannedShotRpm = rpmLookup.isEnabled() ? rpmLookup.rpmForDistance(aimTarget.distanceInches)
                : Config.FLYWHEEL_MATCH_RPM;
    }

    public void updateMatch(double forward, double left, double counterclockwise,
                            boolean toggleFrontLock, boolean stopPreheatPressed, boolean shootPressed,
                            boolean intakeHeld, boolean toggleScoop) {
        // 底盘用手柄指令直接更新。炮台和发射共用随后读到的同一帧位姿。
        drive.drive(forward, left, counterclockwise);
        updateLocalization();
        try {
            turret.updateMatch(toggleFrontLock, aimTarget.degrees);
        } catch (RuntimeException failure) {
            shot.handleOutputFailure(failure);
            throw failure;
        }
        shot.update(stopPreheatPressed, shootPressed, intakeHeld, plannedShotRpm, aimTarget, turret.aimState());
        if (toggleScoop) {
            scoop.toggle();
        }
    }

    public void beginAuto() {
        localization.finishMatchInitialization();
        drive.start();
        autoRoute = new AutoRoute(opening.autoWaypoints());
    }

    public void updateAuto() {
        localization.update();
        AutoRoute.Command command = autoRoute.update(localization.pose());
        drive.drive(command.forward, command.left, command.turn);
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
        if (autoRoute != null) {
            // AUTO 控制循环只计算路线，瞄准预览随遥测更新。
            updateAim();
            telemetry.addData("AUTO 路线", autoRoute.status());
        }
        telemetry.addData("硬件", hardware.status());
        telemetry.addData("底盘", drive.status());
        telemetry.addData("Pinpoint", localization.status());
        Pose2D pose = localization.pose();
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
