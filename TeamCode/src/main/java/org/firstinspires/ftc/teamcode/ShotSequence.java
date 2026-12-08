package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 协调比赛期间的飞轮预热、吸取和一次定时放球动作。 */
final class ShotSequence {
    private enum Phase {
        INACTIVE, IDLE, REVERSING, WAITING_SPEED, OPENING_GATE, FEEDING, CLOSING_GATE, GATE_FAULT
    }

    private static final long NANOS_PER_MILLISECOND = 1_000_000L;

    private final Intake intake;
    private final Gate gate;
    private final Flywheel flywheel;
    private final double minRange = Config.SHOT_MIN_DISTANCE_INCHES;
    private final double maxRange = Config.SHOT_MAX_DISTANCE_INCHES;
    private final boolean rangeConfigured = Double.isFinite(minRange) && Double.isFinite(maxRange)
            && minRange > 0 && minRange < maxRange;
    private final boolean timingConfigured = validShotConfiguration();
    private final double collectPower = Intake.isForwardPower(Config.INTAKE_POWER) ? Config.INTAKE_POWER : 0;

    private Phase phase = Phase.INACTIVE;
    private long phaseStartedNanos;
    private double lockedShotRpm = Double.NaN;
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
        if (!gate.block()) {
            failGate("Gate 启动挡球失败，请重新初始化");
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
        if (phase == Phase.GATE_FAULT) {
            // 输出尚未归零时，子系统会继续尝试；已停的机构不会重复写入。
            intake.stop();
            flywheel.stop();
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

        boolean shooting = isAimPointLocked();
        if (preheatRequested) {
            // 发射时沿用受理时设定的 RPM。第一次按 A 前不读取飞轮编码器。
            if (!shooting) {
                flywheel.setTargetRpm(preheatRpm(plannedRpm));
            }
            flywheel.update();
        }

        if (!shooting) {
            // 只有 Gate 关门等待结束才允许普通收球。
            intake.setPower(phase == Phase.IDLE && intakeHeld ? collectPower : 0);
        } else if (flywheel.hasFault()) {
            finishShot("飞轮故障，本次取消");
        } else {
            advanceShot();
        }
    }

    void stop() {
        if (phase != Phase.INACTIVE) {
            // 先停送料，再关 Gate。调试入口没有启动比赛流程时不写 Gate。
            intake.stop();
            if (!gate.block()) {
                status = "Gate 停止时挡球失败，请重新初始化";
            } else if (phase != Phase.GATE_FAULT) {
                status = "已结束";
            }
            preheatRequested = false;
            phase = Phase.INACTIVE;
            lockedShotRpm = Double.NaN;
        }
        flywheel.stop();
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
        if (Double.isFinite(lockedShotRpm)) {
            telemetry.addData("本次锁定转速 (RPM)", "%.0f", lockedShotRpm);
        }
        telemetry.addData("开门等待 / 送料 / 关门等待 (ms)", "%d / %d / %d",
                Config.GATE_OPEN_DELAY_MS, Config.SHOT_FEED_MS, Config.GATE_CLOSE_DELAY_MS);
    }

    private void beginShot(double rpm, Aim.Target target, Turret.AimState turretAim) {
        if (!Config.SHOOTING_ENABLED) {
            status = "发射尚未启用";
            return;
        }
        String issue = shotIssue(target, turretAim, rpm);
        if (issue != null) {
            status = issue + "，本次取消";
            return;
        }
        if (!timingConfigured || !flywheel.hasReadyCalibration()
                || !gate.canRelease() || !intake.isAvailable()) {
            status = "请校准发射参数、吸取和 Gate";
            return;
        }

        if (!intake.stop()) {
            finishShot("未能确认停吸取，本次取消");
            return;
        }
        // 受理时锁定目标和转速，短反转或等转速时也沿用本次计划。
        lockedShotRpm = rpm;
        flywheel.setTargetRpm(rpm);
        if (Config.INTAKE_REVERSE_MS > 0) {
            if (intake.setPower(-Config.INTAKE_REVERSE_POWER)) {
                enter(Phase.REVERSING, "吸取短反转");
            } else {
                finishShot("吸取反转失败，本次取消");
            }
        } else {
            enter(Phase.WAITING_SPEED, "等待飞轮达到发射转速");
        }
    }

    private void advanceShot() {
        switch (phase) {
            case REVERSING:
                if (phaseElapsed(Config.INTAKE_REVERSE_MS)) {
                    if (intake.stop()) {
                        enter(Phase.WAITING_SPEED, "等待飞轮达到发射转速");
                        openWhenAtSpeed();
                    } else {
                        finishShot("反转后停吸取失败，本次取消");
                    }
                }
                break;
            case WAITING_SPEED:
                openWhenAtSpeed();
                break;
            case OPENING_GATE:
                // 只等 Gate 的机械行程，随后启动双吸取送料。
                if (phaseElapsed(Config.GATE_OPEN_DELAY_MS)) {
                    if (intake.setPower(feedPower())) {
                        enter(Phase.FEEDING, "Gate 开门等待结束，正转送料");
                    } else {
                        finishShot("送料启动失败，本次取消");
                    }
                }
                break;
            case FEEDING:
                if (phaseElapsed(Config.SHOT_FEED_MS)) {
                    finishShot("送料结束，等待 Gate 关门");
                }
                break;
            case CLOSING_GATE:
            case IDLE:
            case INACTIVE:
            case GATE_FAULT:
                break;
        }
    }

    private void openWhenAtSpeed() {
        if (flywheel.isReady()) {
            if (gate.open()) {
                enter(Phase.OPENING_GATE, "等待 Gate 开到放球位");
            } else {
                gate.block();
                failGate("Gate 放球失败，请重新初始化");
            }
        } else if (phaseElapsed(Config.SHOT_READY_TIMEOUT_MS)) {
            finishShot("等待飞轮到速超时，本次取消");
        }
    }

    private String shotIssue(Aim.Target target, Turret.AimState turretAim, double rpm) {
        // Robot 已用同一轮目标计算炮台状态，直接复用这个判断。
        if (!turretAim.isTracking()) {
            return turretAim.description;
        }
        if (!rangeConfigured) {
            return "请配置实测有效射距";
        }
        if (!(target.distanceInches >= minRange && target.distanceInches <= maxRange)) {
            return "目标距离超出实测射距";
        }
        return flywheel.targetIssue(rpm);
    }

    private void finishShot(String message) {
        lockedShotRpm = Double.NaN;
        intake.stop();
        if (gate.isBlockingCommanded()) {
            enter(Phase.IDLE, message);
        } else if (gate.block()) {
            enter(Phase.CLOSING_GATE, message);
        } else {
            failGate("Gate 恢复挡球失败，请重新初始化");
        }
    }

    private void failGate(String message) {
        preheatRequested = false;
        lockedShotRpm = Double.NaN;
        enter(Phase.GATE_FAULT, message);
        flywheel.stop();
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

    private static boolean validShotConfiguration() {
        return Config.SHOT_READY_TIMEOUT_MS > 0
                && Config.GATE_OPEN_DELAY_MS > 0 && Config.SHOT_FEED_MS > 0
                && Intake.isForwardPower(feedPower())
                && (Config.INTAKE_REVERSE_MS == 0
                || (Config.INTAKE_REVERSE_MS > 0 && Intake.isForwardPower(Config.INTAKE_REVERSE_POWER)));
    }

    private static double feedPower() {
        return Double.isNaN(Config.SHOT_FEED_POWER) ? Config.INTAKE_POWER : Config.SHOT_FEED_POWER;
    }
}
