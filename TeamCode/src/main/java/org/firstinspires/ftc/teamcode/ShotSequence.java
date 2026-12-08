package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 协调比赛期间的飞轮预热、吸取和一次定时放球动作。 */
final class ShotSequence {
    private enum Phase { IDLE, PREPARING, REVERSING, WAITING_READY, OPENING_GATE, FEEDING, CLOSING_GATE }

    private static final long NANOS_PER_MILLISECOND = 1_000_000L;

    private final Intake intake;
    private final Gate gate;
    private final Flywheel flywheel;

    private Phase phase = Phase.IDLE;
    private long phaseStartedNanos;
    private double lockedShotRpm = Double.NaN;
    private boolean started;
    private boolean preheatRequested;
    private boolean gateFault;
    private boolean intakeOwned;
    private String status = "未启动";

    ShotSequence(Intake intake, Gate gate, Flywheel flywheel) {
        this.intake = intake;
        this.gate = gate;
        this.flywheel = flywheel;
    }

    void start() {
        if (started) {
            return;
        }
        started = true;
        if (!gate.block()) {
            failGate("Gate 启动挡球失败，请重新初始化");
            return;
        }
        enter(Phase.CLOSING_GATE, "等待 Gate 关到挡球位");
    }

    void update(boolean shootPressedEdge, boolean intakeHeld, double plannedRpm,
                Aim.Target target, Turret.AimState turretAim) {
        if (!started) {
            return;
        }
        if (gateFault) {
            flywheel.stop();
            stopOwnedIntake();
            flywheel.update();
            return;
        }

        if (phase == Phase.CLOSING_GATE) {
            waitForGateClose();
        }
        String aimIssue = shotAimIssue(target, turretAim);
        if (shootPressedEdge) {
            // 首次按 A 就开始预热。只有空闲阶段才接受放球请求。
            preheatRequested = true;
            if (phase == Phase.IDLE) {
                beginShot(plannedRpm, aimIssue);
            }
        }

        boolean shooting = phase != Phase.IDLE && phase != Phase.CLOSING_GATE;
        double shotRpm = Double.isFinite(lockedShotRpm) ? lockedShotRpm : plannedRpm;
        if (shooting && (aimIssue != null || !validRpm(shotRpm))) {
            finishShot((aimIssue == null ? "当前发射转速无效" : aimIssue) + "，本次取消");
            if (!gateFault) {
                flywheel.setTargetRpm(preheatRpm(plannedRpm));
                flywheel.update();
            }
            return;
        }

        flywheel.setTargetRpm(shooting ? shotRpm : preheatRpm(plannedRpm));
        flywheel.update();

        if (!shooting) {
            updateManualIntake(phase == Phase.IDLE && intakeHeld);
        } else if (!flywheel.isRunningAtTarget(shotRpm)) {
            flywheel.stop();
            finishShot("飞轮无法维持发射指令，本次取消");
        } else {
            advanceShot(shotRpm, turretAim == Turret.AimState.READY_ESTIMATED);
        }
    }

    void stop() {
        if (started) {
            // 先停送料，再关 Gate。调试入口没有启动比赛流程时不写 Gate。
            stopOwnedIntake();
            if (!gate.block()) {
                failGate("Gate 停止时挡球失败，请重新初始化");
            } else if (!gateFault) {
                status = "已结束";
            }
            started = false;
            preheatRequested = false;
            phase = Phase.IDLE;
            lockedShotRpm = Double.NaN;
        }
        flywheel.stop();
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

    private void beginShot(double plannedRpm, String aimIssue) {
        if (!Config.SHOOTING_ENABLED) {
            status = "发射尚未启用";
            return;
        }
        if (aimIssue != null) {
            status = aimIssue + "，本次取消";
            return;
        }
        if (!validRpm(plannedRpm)) {
            status = "当前无有效发射转速，请检查定位或转速配置";
            return;
        }
        if (!validShotConfiguration() || !gate.isBlockingCommanded() || !gate.canRelease()
                || !intake.isAvailable()) {
            status = "请校准发射参数、吸取和 Gate";
            return;
        }

        if (!intake.stop()) {
            finishShot("未能确认停吸取，本次取消");
            return;
        }
        intakeOwned = false;
        phase = Phase.PREPARING;
        status = "已停吸取";
    }

    private void updateManualIntake(boolean intakeHeld) {
        if (!intakeHeld || !gate.isBlockingCommanded() || !validPower(Config.INTAKE_POWER)) {
            stopOwnedIntake();
            return;
        }
        if (intake.isAvailable()) {
            intakeOwned = true;
            if (!intake.setPower(Config.INTAKE_POWER)) {
                stopOwnedIntake();
            }
        } else {
            stopOwnedIntake();
        }
    }

    private void advanceShot(double shotRpm, boolean turretReady) {
        switch (phase) {
            case PREPARING:
                if (Config.INTAKE_REVERSE_MS > 0) {
                    intakeOwned = true;
                    if (!intake.setPower(-Config.INTAKE_REVERSE_POWER)) {
                        finishShot("吸取反转失败，本次取消");
                        return;
                    }
                    enter(Phase.REVERSING, "吸取反转");
                } else {
                    enter(Phase.WAITING_READY, "等待炮台和飞轮就绪");
                    openWhenReady(shotRpm, turretReady);
                }
                break;
            case REVERSING:
                if (phaseElapsed(Config.INTAKE_REVERSE_MS)) {
                    if (stopOwnedIntake()) {
                        // 下一轮使用停反转后重新读取的瞄准状态和转速。
                        enter(Phase.WAITING_READY, "等待炮台和飞轮就绪");
                    } else {
                        finishShot("反转后停吸取失败，本次取消");
                    }
                }
                break;
            case WAITING_READY:
                openWhenReady(shotRpm, turretReady);
                break;
            case OPENING_GATE:
                // 开门期间每轮复检，延时结束的那一轮也要满足条件。
                if (!turretReady) {
                    finishShot("开门后炮台失去稳定，本次取消");
                } else if (!flywheel.isReadyFor(shotRpm)) {
                    finishShot("开门后飞轮轴速失去到速状态，本次取消");
                } else if (phaseElapsed(Config.GATE_OPEN_DELAY_MS)) {
                    intakeOwned = true;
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
                break;
        }
    }

    private void openWhenReady(double shotRpm, boolean turretReady) {
        String waitingFor = turretReady ? "飞轮实测到速" : "炮台估计到位";
        if (phaseElapsed(Config.SHOT_READY_TIMEOUT_MS)) {
            finishShot("等待" + waitingFor + "超时，本次取消");
        } else if (!turretReady || !flywheel.isReadyFor(shotRpm)) {
            status = "等待" + waitingFor;
        } else if (gate.open()) {
            // Gate 开始转动后锁住本次转速。炮台继续跟踪同一个场地目标。
            lockedShotRpm = shotRpm;
            enter(Phase.OPENING_GATE, "等待 Gate 开到放球位");
        } else {
            gate.block();
            failGate("Gate 放球失败，请重新初始化");
        }
    }

    private static String shotAimIssue(Aim.Target target, Turret.AimState turretAim) {
        if (!Double.isFinite(target.degrees) || !Double.isFinite(target.distanceInches)) {
            return Turret.AimState.INVALID_TARGET.description;
        }
        double minRange = Config.SHOT_MIN_DISTANCE_INCHES;
        double maxRange = Config.SHOT_MAX_DISTANCE_INCHES;
        if (!Double.isFinite(minRange) || !Double.isFinite(maxRange) || minRange <= 0 || minRange >= maxRange) {
            return "请配置实测有效射距";
        }
        if (target.distanceInches < minRange || target.distanceInches > maxRange) {
            return "目标距离超出实测射距";
        }
        return turretAim.isTracking() ? null : turretAim.description;
    }

    private void finishShot(String message) {
        lockedShotRpm = Double.NaN;
        stopOwnedIntake();
        boolean alreadyBlocking = gate.isBlockingCommanded();
        if (!gate.block()) {
            failGate("Gate 恢复挡球失败，请重新初始化");
        } else if (alreadyBlocking) {
            enter(Phase.IDLE, message);
        } else {
            enter(Phase.CLOSING_GATE, message);
        }
    }

    private void waitForGateClose() {
        if (!validDuration(Config.GATE_CLOSE_DELAY_MS)) {
            status = "请标定 Gate 关门等待时间";
        } else if (phaseElapsed(Config.GATE_CLOSE_DELAY_MS)) {
            enter(Phase.IDLE, "已等待 Gate 关门，可收球");
        }
    }

    private void failGate(String message) {
        gateFault = true;
        preheatRequested = false;
        lockedShotRpm = Double.NaN;
        phase = Phase.IDLE;
        status = message;
        stopOwnedIntake();
        flywheel.stop();
    }

    private boolean stopOwnedIntake() {
        if (!intakeOwned) {
            return true;
        }
        if (intake.stop()) {
            intakeOwned = false;
            return true;
        }
        return false;
    }

    private void enter(Phase next, String message) {
        phase = next;
        phaseStartedNanos = System.nanoTime();
        status = message;
    }

    private boolean phaseElapsed(long milliseconds) {
        return System.nanoTime() - phaseStartedNanos >= milliseconds * NANOS_PER_MILLISECOND;
    }

    private double preheatRpm(double plannedRpm) {
        if (!preheatRequested) {
            return 0;
        }
        double rpm = Double.isNaN(Config.FLYWHEEL_PREHEAT_RPM)
                ? plannedRpm : Config.FLYWHEEL_PREHEAT_RPM;
        return Double.isNaN(rpm) ? 0 : rpm;
    }

    private static boolean validRpm(double rpm) {
        return Double.isFinite(rpm) && rpm > 0;
    }

    private static boolean validShotConfiguration() {
        return Double.isFinite(Config.FLYWHEEL_READY_TOLERANCE_RPM)
                && Config.FLYWHEEL_READY_TOLERANCE_RPM > 0 && Config.FLYWHEEL_READY_DWELL_MS > 0
                && validDuration(Config.SHOT_READY_TIMEOUT_MS)
                && validDuration(Config.GATE_OPEN_DELAY_MS) && validDuration(Config.SHOT_FEED_MS)
                && validPower(feedPower())
                && (Config.INTAKE_REVERSE_MS == 0
                || (validDuration(Config.INTAKE_REVERSE_MS) && validPower(Config.INTAKE_REVERSE_POWER)));
    }

    private static double feedPower() {
        return Double.isNaN(Config.SHOT_FEED_POWER) ? Config.INTAKE_POWER : Config.SHOT_FEED_POWER;
    }

    private static boolean validPower(double power) {
        return Double.isFinite(power) && power > 0 && power <= 1;
    }

    private static boolean validDuration(long milliseconds) {
        return milliseconds > 0 && milliseconds <= Long.MAX_VALUE / NANOS_PER_MILLISECOND;
    }
}
