package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 协调比赛期间的飞轮预热、吸取和一次定时放球动作。 */
final class ShotSequence {
    private enum Phase { IDLE, PREPARING, REVERSING, WAITING_READY, GATE_OPEN }

    private static final long NANOS_PER_MILLISECOND = 1_000_000L;

    private final Intake intake;
    private final Gate gate;
    private final Flywheel flywheel;

    private Phase phase = Phase.IDLE;
    private long phaseStartedNanos;
    private boolean started;
    private boolean gateFault;
    private boolean intakeOwned;
    private boolean intakeNeedsRelease;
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
        if (!gateFault) {
            flywheel.setTargetRpm(preheatRpm());
            status = "待机";
        }
    }

    void update(boolean shootPressedEdge, boolean intakeHeld) {
        if (!started) {
            return;
        }
        if (!intakeHeld) {
            intakeNeedsRelease = false;
        } else if (phase != Phase.IDLE) {
            intakeNeedsRelease = true;
        }

        if (gateFault) {
            flywheel.stop();
            stopOwnedIntake();
            flywheel.update();
            return;
        }

        if (phase == Phase.IDLE && shootPressedEdge) {
            beginShot(intakeHeld);
        }

        boolean shooting = phase != Phase.IDLE;
        flywheel.setTargetRpm(shooting ? Config.FLYWHEEL_MATCH_RPM : preheatRpm());
        flywheel.update();

        if (!shooting) {
            updateManualIntake(intakeHeld);
        } else if (!flywheel.isRunningAtTarget(Config.FLYWHEEL_MATCH_RPM)) {
            flywheel.stop();
            finishShot("飞轮无法维持发射指令，本次取消");
        } else {
            advanceShot();
        }
    }

    void stop() {
        if (started) {
            // 只有已经启动过的比赛流程才会在结束时下发挡球位。
            if (!gate.block()) {
                failGate("Gate 停止时挡球失败，请重新初始化");
            } else if (!gateFault) {
                status = "已结束";
            }
            stopOwnedIntake();
            started = false;
            phase = Phase.IDLE;
        }
        flywheel.stop();
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("发射阶段", phase);
        telemetry.addData("发射状态", status);
        telemetry.addData("发射启用 / 吸取待松键", "%s / %s",
                Config.SHOOTING_ENABLED, intakeNeedsRelease);
    }

    private void beginShot(boolean intakeHeld) {
        if (!Config.SHOOTING_ENABLED) {
            status = "发射尚未启用";
            return;
        }
        if (!validShotConfiguration() || !gate.canRelease() || !intake.isAvailable()) {
            status = "请校准发射参数、吸取和 Gate";
            return;
        }

        intakeNeedsRelease = intakeHeld;
        if (!intake.stop()) {
            finishShot("未能确认停吸取，本次取消");
            return;
        }
        intakeOwned = false;
        phase = Phase.PREPARING;
        status = "已停吸取";
    }

    private void updateManualIntake(boolean intakeHeld) {
        if (!intakeHeld || intakeNeedsRelease || !validPower(Config.INTAKE_POWER)) {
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

    private void advanceShot() {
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
                    enter(Phase.WAITING_READY, "等待飞轮实测到速");
                    openWhenReady();
                }
                break;
            case REVERSING:
                if (phaseElapsed(Config.INTAKE_REVERSE_MS)) {
                    if (stopOwnedIntake()) {
                        // 下一轮使用停反转后重新读取的转速，再决定是否放球。
                        enter(Phase.WAITING_READY, "等待飞轮实测到速");
                    } else {
                        finishShot("反转后停吸取失败，本次取消");
                    }
                }
                break;
            case WAITING_READY:
                openWhenReady();
                break;
            case GATE_OPEN:
                if (phaseElapsed(Config.GATE_OPEN_MS)) {
                    finishShot("放球窗口结束，已请求挡球");
                }
                break;
            case IDLE:
                break;
        }
    }

    private void openWhenReady() {
        if (phaseElapsed(Config.SHOT_READY_TIMEOUT_MS)) {
            finishShot("等待飞轮到速超时，本次取消");
        } else if (flywheel.isReadyFor(Config.FLYWHEEL_MATCH_RPM)) {
            if (gate.open()) {
                enter(Phase.GATE_OPEN, "放球窗口进行中");
            } else {
                // 放球指令失败后，立即尝试恢复挡球并锁定比赛机构。
                gate.block();
                failGate("Gate 放球失败，请重新初始化");
            }
        }
    }

    private void finishShot(String message) {
        stopOwnedIntake();
        phase = Phase.IDLE;
        if (gate.block()) {
            status = message;
        } else {
            failGate("Gate 恢复挡球失败，请重新初始化");
        }
    }

    private void failGate(String message) {
        gateFault = true;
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

    private static double preheatRpm() {
        double rpm = Double.isNaN(Config.FLYWHEEL_PREHEAT_RPM)
                ? Config.FLYWHEEL_MATCH_RPM : Config.FLYWHEEL_PREHEAT_RPM;
        return Double.isNaN(rpm) ? 0 : rpm;
    }

    private static boolean validShotConfiguration() {
        return Double.isFinite(Config.FLYWHEEL_MATCH_RPM) && Config.FLYWHEEL_MATCH_RPM > 0
                && Double.isFinite(Config.FLYWHEEL_READY_TOLERANCE_RPM)
                && Config.FLYWHEEL_READY_TOLERANCE_RPM > 0 && Config.FLYWHEEL_READY_DWELL_MS > 0
                && validDuration(Config.SHOT_READY_TIMEOUT_MS) && validDuration(Config.GATE_OPEN_MS)
                && (Config.INTAKE_REVERSE_MS == 0
                || (validDuration(Config.INTAKE_REVERSE_MS) && validPower(Config.INTAKE_REVERSE_POWER)));
    }

    private static boolean validPower(double power) {
        return Double.isFinite(power) && power > 0 && power <= 1;
    }

    private static boolean validDuration(long milliseconds) {
        return milliseconds > 0 && milliseconds <= Long.MAX_VALUE / NANOS_PER_MILLISECOND;
    }
}
