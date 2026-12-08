package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 协调比赛期间的飞轮预热、吸取和一次定时放球动作。 */
final class ShotSequence {
    private enum Phase {
        INACTIVE, IDLE, REVERSING, WAITING_SPEED, OPENING_GATE, FEEDING, CLOSING_GATE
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
    private boolean preheatRequested;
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
        // 如果首次关门写入抛出异常，STOP 仍会尝试关门。
        phase = Phase.CLOSING_GATE;
        if (!gate.block()) {
            enter(Phase.INACTIVE, gate.status());
            return;
        }
        enter(Phase.CLOSING_GATE, Config.GATE_CLOSE_DELAY_MS > 0
                ? "等待 Gate 关到挡球位" : "请标定 Gate 关门等待时间");
    }

    void update(boolean shootPressedEdge, boolean intakeHeld, double plannedRpm,
                Aim.Target target, Turret.AimState turretAim) {
        if (phase == Phase.INACTIVE) {
            return;
        }
        if (phase == Phase.CLOSING_GATE && Config.GATE_CLOSE_DELAY_MS > 0
                && phaseElapsed(Config.GATE_CLOSE_DELAY_MS)) {
            enter(Phase.IDLE, "已等待 Gate 关门，可收球");
        }
        preheatRequested |= shootPressedEdge;
        if (shootPressedEdge && phase == Phase.IDLE) {
            beginShot(plannedRpm, target, turretAim);
        }

        if (isAimPointLocked()) {
            flywheel.update();
            advanceShot();
            return;
        }
        if (preheatRequested) {
            flywheel.setTargetRpm(preheatRpm(plannedRpm));
            flywheel.update();
        }
        intake.collect(phase == Phase.IDLE && intakeHeld);
    }

    void stop() {
        intake.stop();
        flywheel.stop();
        if (phase != Phase.INACTIVE) {
            gate.block();
            status = "已结束";
            preheatRequested = false;
            phase = Phase.INACTIVE;
        }
    }

    boolean isAimPointLocked() {
        return phase == Phase.REVERSING || phase == Phase.WAITING_SPEED
                || phase == Phase.OPENING_GATE || phase == Phase.FEEDING;
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("发射阶段", phase);
        telemetry.addData("发射状态", status);
        telemetry.addData("发射启用", Config.SHOOTING_ENABLED);
        telemetry.addData("实测有效射距 (in)", "%.1f 至 %.1f",
                Config.SHOT_MIN_DISTANCE_INCHES, Config.SHOT_MAX_DISTANCE_INCHES);
        telemetry.addData("飞轮预热已请求", preheatRequested);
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
        switch (phase) {
            case REVERSING:
                if (phaseElapsed(Config.INTAKE_REVERSE_MS)) {
                    intake.stopForShot();
                    enter(Phase.WAITING_SPEED, "等待飞轮达到发射转速");
                    openWhenAtSpeed();
                }
                break;
            case WAITING_SPEED:
                openWhenAtSpeed();
                break;
            case OPENING_GATE:
                // 只等 Gate 的机械行程，随后启动双吸取送料。
                if (phaseElapsed(Config.GATE_OPEN_DELAY_MS)) {
                    intake.feed();
                    enter(Phase.FEEDING, "Gate 开门等待结束，正转送料");
                }
                break;
            case FEEDING:
                if (phaseElapsed(Config.SHOT_FEED_MS)) {
                    intake.stopForShot();
                    gate.block();
                    enter(Phase.CLOSING_GATE, "送料结束，等待 Gate 关门");
                }
                break;
            case CLOSING_GATE:
            case IDLE:
            case INACTIVE:
                break;
        }
    }

    private void openWhenAtSpeed() {
        if (flywheel.isReady()) {
            gate.open();
            enter(Phase.OPENING_GATE, "等待 Gate 开到放球位");
        } else if (phaseElapsed(Config.SHOT_READY_TIMEOUT_MS)) {
            enter(Phase.IDLE, "等待飞轮到速超时，本次取消");
        }
    }

    private void enter(Phase next, String message) {
        phase = next;
        phaseStartedNanos = System.nanoTime();
        status = message;
    }

    private boolean phaseElapsed(long milliseconds) {
        return (System.nanoTime() - phaseStartedNanos) / NANOS_PER_MILLISECOND >= milliseconds;
    }

    private static double preheatRpm(double plannedRpm) {
        double rpm = Double.isNaN(Config.FLYWHEEL_PREHEAT_RPM)
                ? plannedRpm : Config.FLYWHEEL_PREHEAT_RPM;
        return Double.isNaN(rpm) ? 0 : rpm;
    }
}
