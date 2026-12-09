package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 协调比赛期间的飞轮预热、吸取和一次定时放球动作。 */
final class ShotSequence {
    private enum Phase {
        INACTIVE(0, false),
        GATE_UNAVAILABLE(0, false),
        IDLE(0, false),
        REVERSING(Config.INTAKE_REVERSE_MS, true),
        WAITING_TO_OPEN(Config.SHOT_READY_TIMEOUT_MS, true),
        OPENING_GATE(Config.GATE_OPEN_DELAY_MS, true),
        FEEDING(Config.SHOT_FEED_MS, true),
        CLOSING_GATE(Config.GATE_CLOSE_DELAY_MS, false);

        final long durationMs;
        final boolean locksTarget;

        Phase(long durationMs, boolean locksTarget) {
            this.durationMs = durationMs;
            this.locksTarget = locksTarget;
        }
    }

    private static final long NANOS_PER_MILLISECOND = 1_000_000L;

    private final Intake intake;
    private final Gate gate;
    private final Flywheel flywheel;
    private final ShotTiming timing = new ShotTiming();
    private final double minRange = Config.SHOT_MIN_DISTANCE_INCHES;
    private final double maxRange = Config.SHOT_MAX_DISTANCE_INCHES;
    private final boolean rangeConfigured = Double.isFinite(minRange) && Double.isFinite(maxRange)
            && minRange > 0 && minRange < maxRange;

    private Phase phase = Phase.INACTIVE;
    private long phaseStartedNanos;
    private long gateOpenedNanos;
    private boolean preheatEnabled;
    private String status = "未启动";

    ShotSequence(Intake intake, Gate gate, Flywheel flywheel) {
        this.intake = intake;
        this.gate = gate;
        this.flywheel = flywheel;
    }

    void start() {
        if (phase != Phase.INACTIVE) {
            return;
        }
        preheatEnabled = true;
        // 如果首次关门写入抛出异常，STOP 仍会尝试关门。
        phase = Phase.CLOSING_GATE;
        if (!gate.block()) {
            // 飞轮预热独立运行。收球和放球仍从 Gate 挡球完成后的 IDLE 进入。
            enter(Phase.GATE_UNAVAILABLE, gate.status());
            return;
        }
        enter(Phase.CLOSING_GATE, Config.GATE_CLOSE_DELAY_MS > 0
                ? "等待 Gate 关到挡球位" : "请标定 GATE_CLOSE_DELAY_MS");
    }

    void update(boolean stopPreheatPressedEdge, boolean shootPressedEdge, boolean intakeHeld,
                double plannedRpm, Aim.Target target, Turret.AimState turretAim) {
        if (phase == Phase.INACTIVE) {
            return;
        }
        if (phase == Phase.CLOSING_GATE && intake.stop() && phaseElapsed()) {
            enter(Phase.IDLE, "已等待 Gate 关门，可收球");
        }
        preheatEnabled &= !stopPreheatPressedEdge;
        try {
            if (shootPressedEdge && phase == Phase.IDLE) {
                beginShot(plannedRpm, turretAim);
            }
            if (isAimPointLocked()) {
                updateActiveShot(plannedRpm, target, turretAim);
                if (!isAimPointLocked() && !preheatEnabled) {
                    flywheel.stop();
                }
                return;
            }
        } catch (RuntimeException failure) {
            handleOutputFailure(failure);
            throw failure;
        }
        if (preheatEnabled) {
            double rpm = Double.isNaN(Config.FLYWHEEL_PREHEAT_RPM)
                    ? plannedRpm : Config.FLYWHEEL_PREHEAT_RPM;
            // 动态转速暂时算不出时，沿用飞轮已有设定。新发射仍使用当轮的目标和 RPM。
            if (!Double.isNaN(rpm)) {
                flywheel.setTargetRpm(rpm);
            }
            flywheel.update();
        } else {
            flywheel.stop();
        }
        if (phase == Phase.IDLE) {
            intake.collect(intakeHeld);
        }
    }

    void handleOutputFailure(RuntimeException failure) {
        try {
            endShot("机构故障，取消本次发射", intake.stop());
        } catch (RuntimeException closeFailure) {
            if (failure != closeFailure) {
                failure.addSuppressed(closeFailure);
            }
        } finally {
            flywheel.stop();
        }
    }

    void stop() {
        preheatEnabled = false;
        intake.stop();
        flywheel.stop();
        if (phase != Phase.INACTIVE) {
            gate.block();
            status = "已结束";
            phase = Phase.INACTIVE;
        }
    }

    boolean isAimPointLocked() {
        return phase.locksTarget;
    }

    void setTimingFrame(FieldVelocity velocity, double targetDegrees, double commandedDegrees) {
        timing.setFrame(velocity, targetDegrees, commandedDegrees);
    }

    double secondsUntilEstimatedRelease(long now) {
        double elapsedMs = phase == Phase.OPENING_GATE || phase == Phase.FEEDING
                ? (now - gateOpenedNanos) / (double) NANOS_PER_MILLISECOND : 0;
        return Math.max(0, Config.RUN_AND_SHOOT_GATE_TO_RELEASE_MS - elapsedMs) / 1_000.0;
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("发射阶段", phase);
        telemetry.addData("发射状态", phase == Phase.WAITING_TO_OPEN ? "等待开 Gate · " + status : status);
        telemetry.addData("发射启用", Config.SHOOTING_ENABLED);
        telemetry.addData("实测有效射距 (in)", "%.1f 至 %.1f",
                Config.SHOT_MIN_DISTANCE_INCHES, Config.SHOT_MAX_DISTANCE_INCHES);
        telemetry.addData("飞轮预热", preheatEnabled ? "开启" : "关闭");
        if (isAimPointLocked()) {
            telemetry.addData("本次发射转速 (RPM)", "%.0f", flywheel.targetRpm());
        }
        telemetry.addData("开门等待 / 送料 / 关门等待 (ms)", "%d / %d / %d",
                Config.GATE_OPEN_DELAY_MS, Config.SHOT_FEED_MS, Config.GATE_CLOSE_DELAY_MS);
        timing.addTelemetry(telemetry);
    }

    private void beginShot(double rpm, Turret.AimState turretAim) {
        if (!Config.SHOOTING_ENABLED) {
            status = "发射尚未启用";
            return;
        }
        // 有效定位下的普通对准误差由开门等待阶段处理。
        if (turretAim.cancelsShot || turretAim == Turret.AimState.INVALID_TARGET) {
            status = turretAim.description;
            return;
        }
        String setupIssue = getShotSetupIssue();
        if (setupIssue != null) {
            status = setupIssue;
            return;
        }

        String issue = flywheel.trySetTargetRpm(rpm);
        if (issue != null) {
            status = issue;
            return;
        }
        if (!intake.stop()) {
            endShot("取消本次发射", false);
            return;
        }

        timing.accept(System.nanoTime(), flywheel.shaftRpm());
        // 受理后锁定目标点，开门前可根据当前射距更新 RPM。
        if (Config.INTAKE_REVERSE_MS > 0) {
            intake.reverseForShot();
            enter(Phase.REVERSING, "吸取短反转");
        } else {
            enter(Phase.WAITING_TO_OPEN, "条件未齐备");
        }
    }

    private String getShotSetupIssue() {
        if (!rangeConfigured) {
            return "请配置实测有效射距";
        }
        if (!gate.canRelease()) {
            return "请标定不同的 Gate 挡球位和放球位";
        }
        if (Config.GATE_OPEN_DELAY_MS <= 0) {
            return "请标定 GATE_OPEN_DELAY_MS";
        }
        if (Config.SHOT_FEED_MS <= 0) {
            return "请标定 SHOT_FEED_MS";
        }
        if (Config.SHOT_READY_TIMEOUT_MS <= 0) {
            return "请标定 SHOT_READY_TIMEOUT_MS";
        }
        if (!flywheel.hasReadyCalibration()) {
            return "请标定 FLYWHEEL_READY_TOLERANCE_RPM";
        }
        return intake.canFeed() ? null : "请检查吸取电机映射、方向及送料和反转功率";
    }

    private String getGateOpeningIssue(double plannedRpm, Aim.Target target, Turret.AimState turretAim) {
        if (!turretAim.isTracking()) {
            return turretAim.description;
        }
        if (!(target.distanceInches >= minRange && target.distanceInches <= maxRange)) {
            return "目标距离超出实测射距";
        }
        if (plannedRpm != flywheel.targetRpm() || !flywheel.isReady()) {
            return "飞轮尚未达到发射转速";
        }
        return null;
    }

    private void updateActiveShot(double plannedRpm, Aim.Target target, Turret.AimState turretAim) {
        if (turretAim.cancelsShot) {
            endShot(turretAim.description + "，取消本次发射", intake.stop());
            return;
        }
        if ((phase == Phase.REVERSING || phase == Phase.WAITING_TO_OPEN)
                && Double.isFinite(plannedRpm) && plannedRpm != flywheel.targetRpm()) {
            String rpmIssue = flywheel.trySetTargetRpm(plannedRpm);
            if (rpmIssue != null) {
                endShot(rpmIssue + "，取消本次发射", intake.stop());
                return;
            }
        }
        flywheel.update();
        advanceShot(plannedRpm, target, turretAim);
    }

    private void advanceShot(double plannedRpm, Aim.Target target, Turret.AimState turretAim) {
        if (phase != Phase.WAITING_TO_OPEN && !phaseElapsed()) {
            return;
        }

        switch (phase) {
            case REVERSING:
                if (!intake.stop()) {
                    endShot("取消本次发射", false);
                    break;
                }
                enter(Phase.WAITING_TO_OPEN, "条件未齐备");
                advanceWaitingToOpen(plannedRpm, target, turretAim);
                break;
            case WAITING_TO_OPEN:
                advanceWaitingToOpen(plannedRpm, target, turretAim);
                break;
            case OPENING_GATE:
                intake.feed();
                enter(Phase.FEEDING, "Gate 开门等待结束，正转送料");
                timing.feed(phaseStartedNanos, flywheel.shaftRpm());
                break;
            case FEEDING:
                endShot("送料结束，等待 Gate 关门", intake.stop());
                break;
            default:
                break;
        }
    }

    private void endShot(String message, boolean intakeStopped) {
        boolean gateNeedsTimeToClose = phase == Phase.OPENING_GATE || phase == Phase.FEEDING;
        // 两台吸取写零失败时也立刻关门。关门阶段继续重试写零。
        gate.block();
        enter(gateNeedsTimeToClose || !intakeStopped ? Phase.CLOSING_GATE : Phase.IDLE,
                intakeStopped ? message : message + " · 吸取停机失败，重试中");
    }

    private void advanceWaitingToOpen(double plannedRpm, Aim.Target target, Turret.AimState turretAim) {
        if (phaseElapsed()) {
            endShot("等待开 Gate 条件超时，本次取消", intake.stop());
            return;
        }
        String issue = getGateOpeningIssue(plannedRpm, target, turretAim);
        if (issue == null) {
            gate.open();
            enter(Phase.OPENING_GATE, "等待 Gate 开到放球位");
            gateOpenedNanos = phaseStartedNanos;
            timing.openGate(gateOpenedNanos, flywheel.shaftRpm());
        } else {
            status = issue;
        }
    }

    private void enter(Phase next, String message) {
        phase = next;
        phaseStartedNanos = System.nanoTime();
        status = message;
    }

    private boolean phaseElapsed() {
        return phase.durationMs > 0
                && (System.nanoTime() - phaseStartedNanos) / NANOS_PER_MILLISECOND >= phase.durationMs;
    }
}
