package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 协调比赛期间的飞轮预热、吸取和一次定时放球动作。 */
final class ShotSequence {
    private enum Phase {
        INACTIVE(0, false),
        GATE_UNAVAILABLE(0, false),
        IDLE(0, false),
        REVERSING(Config.INTAKE_REVERSE_MS, true),
        WAITING_SPEED(Config.SHOT_READY_TIMEOUT_MS, true),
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
    private final double minRange = Config.SHOT_MIN_DISTANCE_INCHES;
    private final double maxRange = Config.SHOT_MAX_DISTANCE_INCHES;
    private final boolean rangeConfigured = Double.isFinite(minRange) && Double.isFinite(maxRange)
            && minRange > 0 && minRange < maxRange;
    private final boolean timingConfigured = Config.SHOT_READY_TIMEOUT_MS > 0
            && Config.GATE_OPEN_DELAY_MS > 0 && Config.SHOT_FEED_MS > 0;

    private Phase phase = Phase.INACTIVE;
    private long phaseStartedNanos;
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
                ? "等待 Gate 关到挡球位" : "请标定 Gate 关门等待时间");
    }

    void update(boolean stopPreheatPressedEdge, boolean shootPressedEdge, boolean intakeHeld,
                double plannedRpm, Aim.Target target, Turret.AimState turretAim) {
        if (phase == Phase.INACTIVE) {
            return;
        }
        if (phase == Phase.CLOSING_GATE && phaseElapsed()) {
            enter(Phase.IDLE, "已等待 Gate 关门，可收球");
        }
        preheatEnabled &= !stopPreheatPressedEdge;
        if (isAimPointLocked()
                && (turretAim == Turret.AimState.UNWINDING || turretAim == Turret.AimState.OUT_OF_RANGE)) {
            cancelShotForTurret(turretAim);
        }
        if (shootPressedEdge && phase == Phase.IDLE) {
            beginShot(plannedRpm, target, turretAim);
        }

        if (isAimPointLocked()) {
            flywheel.update();
            advanceShot();
            // 关闭预热后，等本次发射结束或取消，再停止飞轮。
            if (!preheatEnabled && !isAimPointLocked()) {
                flywheel.stop();
            }
            return;
        }
        if (preheatEnabled) {
            double rpm = Double.isNaN(Config.FLYWHEEL_PREHEAT_RPM)
                    ? plannedRpm : Config.FLYWHEEL_PREHEAT_RPM;
            // 动态转速暂时算不出时，沿用飞轮已有设定。新发射仍使用当轮的目标和 RPM。
            if (!Double.isNaN(rpm)) {
                flywheel.setTargetRpm(rpm);
            }
            flywheel.update();
        } else if (stopPreheatPressedEdge) {
            flywheel.stop();
        }
        if (phase == Phase.IDLE) {
            intake.collect(intakeHeld);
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

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("发射阶段", phase);
        telemetry.addData("发射状态", status);
        telemetry.addData("发射启用", Config.SHOOTING_ENABLED);
        telemetry.addData("实测有效射距 (in)", "%.1f 至 %.1f",
                Config.SHOT_MIN_DISTANCE_INCHES, Config.SHOT_MAX_DISTANCE_INCHES);
        telemetry.addData("飞轮预热", preheatEnabled ? "开启" : "关闭");
        if (isAimPointLocked()) {
            telemetry.addData("本次锁定转速 (RPM)", "%.0f", flywheel.targetRpm());
        }
        telemetry.addData("开门等待 / 送料 / 关门等待 (ms)", "%d / %d / %d",
                Config.GATE_OPEN_DELAY_MS, Config.SHOT_FEED_MS, Config.GATE_CLOSE_DELAY_MS);
    }

    private void beginShot(double rpm, Aim.Target target, Turret.AimState turretAim) {
        if (!Config.SHOOTING_ENABLED) {
            status = "发射尚未启用";
            return;
        }
        if (!turretAim.isTracking()) {
            status = turretAim.description;
            return;
        }
        if (!rangeConfigured || !(target.distanceInches >= minRange && target.distanceInches <= maxRange)) {
            status = rangeConfigured ? "目标距离超出实测射距" : "请配置实测有效射距";
            return;
        }
        if (!timingConfigured || !flywheel.hasReadyCalibration() || !gate.canRelease() || !intake.canFeed()) {
            status = "请校准发射参数、吸取和 Gate";
            return;
        }

        String issue = flywheel.trySetTargetRpm(rpm);
        if (issue != null) {
            status = issue;
            return;
        }
        intake.stopForShot();

        // 接受后由发射阶段锁定当前目标，飞轮沿用刚设定的 RPM。
        if (Config.INTAKE_REVERSE_MS > 0) {
            intake.reverseForShot();
            enter(Phase.REVERSING, "吸取短反转");
        } else {
            enter(Phase.WAITING_SPEED, "等待飞轮达到发射转速");
        }
    }

    private void advanceShot() {
        // 等转速是事件驱动，到速即可开门。其余阶段到时才推进。
        if (phase == Phase.WAITING_SPEED && tryOpenGateAtSpeed()) {
            return;
        }
        if (!phaseElapsed()) {
            return;
        }

        switch (phase) {
            case REVERSING:
                intake.stopForShot();
                enter(Phase.WAITING_SPEED, "等待飞轮达到发射转速");
                tryOpenGateAtSpeed();
                break;
            case WAITING_SPEED:
                enter(Phase.IDLE, "等待飞轮到速超时，本次取消");
                break;
            case OPENING_GATE:
                intake.feed();
                enter(Phase.FEEDING, "Gate 开门等待结束，正转送料");
                break;
            case FEEDING:
                intake.stopForShot();
                gate.block();
                enter(Phase.CLOSING_GATE, "送料结束，等待 Gate 关门");
                break;
            default:
                break;
        }
    }

    private void cancelShotForTurret(Turret.AimState turretAim) {
        boolean gateWasOpen = phase == Phase.OPENING_GATE || phase == Phase.FEEDING;
        intake.stopForShot();
        gate.block();
        if (!preheatEnabled) {
            flywheel.stop();
        }
        enter(gateWasOpen ? Phase.CLOSING_GATE : Phase.IDLE, turretAim.description + "，取消本次发射");
    }

    private boolean tryOpenGateAtSpeed() {
        if (!flywheel.isReady()) {
            return false;
        }
        gate.open();
        enter(Phase.OPENING_GATE, "等待 Gate 开到放球位");
        return true;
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
