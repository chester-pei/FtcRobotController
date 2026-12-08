package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Servo;

final class Turret {
    private enum Mode { AUTO, FORWARD_LOCK }

    enum AimState {
        NOT_CONFIGURED("请校准双舵机炮台、机械角度和限位"),
        STARTUP_NOT_CONFIGURED("请标定炮台开局回正等待时间"),
        STARTUP_CENTERING("炮台开局回正，等待机构稳定"),
        FORWARD_LOCKED("炮台回正固定"),
        INVALID_TARGET("定位或瞄准目标无效"),
        OUT_OF_RANGE("目标角超出炮台机械范围"),
        READY_NOT_CONFIGURED("请标定炮台到位容差与稳定时间"),
        OUTPUT_FAILED("炮台舵机输出失败"),
        SETTLING("炮台正在对准"),
        READY_ESTIMATED("炮台估计已到位");

        final String description;

        AimState(String description) {
            this.description = description;
        }

        boolean isTracking() {
            return this == SETTLING || this == READY_ESTIMATED;
        }
    }

    private final Servo primary;
    private final Servo secondary;
    private Mode mode = Mode.AUTO;
    private AimState aimState = AimState.NOT_CONFIGURED;
    private final boolean pairConfigured;
    private long startupCommandNanos;
    private double commandedDegrees = Double.NaN;
    private double primaryPosition = Double.NaN;
    private double secondaryPosition = Double.NaN;
    private long lastUpdateNanos;
    private long stableSinceNanos;
    private double stableTargetDegrees = Double.NaN;
    private String status = "等待炮台指令";

    Turret(Servo primary, Servo secondary) {
        this.primary = primary;
        this.secondary = secondary;
        pairConfigured = hasCalibratedPath();
    }

    void startMatch() {
        if (aimState == AimState.OUTPUT_FAILED) {
            return;
        }
        mode = Mode.AUTO;
        startupCommandNanos = 0;
        stableSinceNanos = 0;
        setAimState(pairConfigured ? AimState.STARTUP_CENTERING : AimState.NOT_CONFIGURED);
    }

    void updateMatch(boolean toggleFrontLock, double targetDegrees) {
        if (toggleFrontLock) {
            mode = mode == Mode.AUTO ? Mode.FORWARD_LOCK : Mode.AUTO;
            stableSinceNanos = 0;
        }
        if (!pairConfigured || aimState == AimState.OUTPUT_FAILED) {
            return;
        }

        long now = System.nanoTime();
        if ((aimState == AimState.STARTUP_CENTERING || aimState == AimState.STARTUP_NOT_CONFIGURED)
                && !finishStartupCentering(now)) {
            return;
        }
        if (mode == Mode.FORWARD_LOCK) {
            setAimState(AimState.FORWARD_LOCKED);
            moveToward(0, now);
        } else if (!Double.isFinite(targetDegrees)) {
            holdPosition(AimState.INVALID_TARGET, now);
        } else if (targetDegrees < Config.TURRET_RIGHT_DEGREES || targetDegrees > Config.TURRET_LEFT_DEGREES) {
            holdPosition(AimState.OUT_OF_RANGE, now);
        } else {
            moveToward(targetDegrees, now);
            if (aimState != AimState.OUTPUT_FAILED) {
                updateEstimatedReadiness(targetDegrees, now);
            }
        }
    }

    void runTuning(Config.TuningTest test) {
        if (aimState == AimState.OUTPUT_FAILED) {
            return;
        }
        switch (test) {
            case TURRET_PRIMARY_CENTER:
            case TURRET_SECONDARY_CENTER:
                tuneSingleCenter(test == Config.TuningTest.TURRET_SECONDARY_CENTER);
                break;
            case TURRET_CENTER:
                tuneCenter();
                break;
            case TURRET_MIN:
            case TURRET_MAX:
                tuneLimit(test == Config.TuningTest.TURRET_MAX);
                break;
            default:
                break;
        }
    }

    private void tuneSingleCenter(boolean useSecondary) {
        Servo servo = useSecondary ? secondary : primary;
        double center = useSecondary ? Config.TURRET_SECONDARY_CENTER_POSITION : Config.TURRET_CENTER_POSITION;
        if (servo == null || !Config.isServoPosition(center)) {
            status = "请填写待测舵机名称和正前方指令";
            return;
        }
        status = useSecondary ? "辅助舵机正前方测试" : "主舵机正前方测试";
        double lastPosition = useSecondary ? secondaryPosition : primaryPosition;
        if (lastPosition != center) {
            writeServoPosition(servo, center);
        }
    }

    private void tuneCenter() {
        if (primary == null || secondary == null || !Config.isServoPosition(Config.TURRET_CENTER_POSITION)
                || !Config.isServoPosition(Config.TURRET_SECONDARY_CENTER_POSITION)) {
            status = "请填写两只舵机名称和已确认的正前方指令";
            return;
        }
        status = "双舵机正前方测试";
        if (!Double.isFinite(commandedDegrees)) {
            writePair(0);
        }
    }

    private void tuneLimit(boolean leftLimit) {
        if (!pairConfigured) {
            status = "请填写两只舵机标定、机械角限位和角度变化率";
            return;
        }
        status = leftLimit ? "双舵机左端测试" : "双舵机右端测试";
        moveToward(leftLimit ? Config.TURRET_LEFT_DEGREES : Config.TURRET_RIGHT_DEGREES, System.nanoTime());
    }

    AimState aimState() {
        return aimState;
    }

    String status() {
        return mode + " · " + status;
    }

    double commandedDegrees() {
        return commandedDegrees;
    }

    double primaryPosition() {
        return primaryPosition;
    }

    double secondaryPosition() {
        return secondaryPosition;
    }

    private boolean hasCalibratedPath() {
        return primary != null && secondary != null
                && validPositions(Config.TURRET_RIGHT_POSITION, Config.TURRET_CENTER_POSITION,
                                  Config.TURRET_LEFT_POSITION)
                && validPositions(Config.TURRET_SECONDARY_RIGHT_POSITION, Config.TURRET_SECONDARY_CENTER_POSITION,
                                  Config.TURRET_SECONDARY_LEFT_POSITION)
                && Config.TURRET_RIGHT_DEGREES >= -180 && Config.TURRET_RIGHT_DEGREES < 0
                && Config.TURRET_LEFT_DEGREES > 0 && Config.TURRET_LEFT_DEGREES <= 180
                && Double.isFinite(Config.TURRET_DEGREES_PER_SECOND) && Config.TURRET_DEGREES_PER_SECOND > 0;
    }

    private static boolean validPositions(double right, double center, double left) {
        return Config.isServoPosition(right) && Config.isServoPosition(left)
                && center > Math.min(right, left)
                && center < Math.max(right, left);
    }

    private void holdPosition(AimState state, long now) {
        stableSinceNanos = 0;
        lastUpdateNanos = now;
        setAimState(state);
    }

    private void setAimState(AimState state) {
        aimState = state;
        status = state.description;
    }

    private boolean finishStartupCentering(long now) {
        if (Config.TURRET_STARTUP_SETTLE_MS <= 0) {
            setAimState(AimState.STARTUP_NOT_CONFIGURED);
            return false;
        }

        if (startupCommandNanos == 0) {
            // 初始实际角度未知。发一次正前方指令，再按实测最长回正耗时等待。
            setAimState(AimState.STARTUP_CENTERING);
            writePair(0);
            startupCommandNanos = System.nanoTime();
            return false;
        }
        if ((now - startupCommandNanos) / 1_000_000L < Config.TURRET_STARTUP_SETTLE_MS) {
            return false;
        }

        // 回正等待时间不计入自动跟踪的第一步转动。
        lastUpdateNanos = now;
        return true;
    }

    private void updateEstimatedReadiness(double targetDegrees, long now) {
        double tolerance = Config.TURRET_READY_TOLERANCE_DEGREES;
        if (!Double.isFinite(tolerance) || tolerance <= 0 || Config.TURRET_READY_DWELL_MS <= 0) {
            setAimState(AimState.READY_NOT_CONFIGURED);
            return;
        }

        // 位置舵机没有轴角反馈。指令进入容差后还要给机构留实测稳定时间。
        if (Math.abs(commandedDegrees - targetDegrees) > tolerance) {
            stableSinceNanos = 0;
            setAimState(AimState.SETTLING);
            return;
        }
        if (stableSinceNanos == 0 || Math.abs(targetDegrees - stableTargetDegrees) > tolerance) {
            stableSinceNanos = now;
            stableTargetDegrees = targetDegrees;
        }
        boolean ready = (now - stableSinceNanos) / 1_000_000L >= Config.TURRET_READY_DWELL_MS;
        setAimState(ready ? AimState.READY_ESTIMATED : AimState.SETTLING);
    }

    private void moveToward(double targetDegrees, long now) {
        if (!Double.isFinite(commandedDegrees)) {
            // 独立调试入口从已标定的正前方开始。比赛入口先完成开局回正。
            writePair(0);
        } else {
            double dt = Math.min(.1, Math.max(0, (now - lastUpdateNanos) * 1e-9));
            double step = Config.TURRET_DEGREES_PER_SECOND * dt;
            double difference = targetDegrees - commandedDegrees;
            double next = commandedDegrees + Math.copySign(Math.min(step, Math.abs(difference)), difference);
            if (next != commandedDegrees) {
                writePair(next);
            }
        }
        lastUpdateNanos = now;
    }

    private void writePair(double degrees) {
        double first = positionFor(degrees,
                Config.TURRET_RIGHT_POSITION, Config.TURRET_CENTER_POSITION, Config.TURRET_LEFT_POSITION);
        double second = positionFor(degrees, Config.TURRET_SECONDARY_RIGHT_POSITION,
                Config.TURRET_SECONDARY_CENTER_POSITION, Config.TURRET_SECONDARY_LEFT_POSITION);
        if (writeServoPosition(primary, first) && writeServoPosition(secondary, second)) {
            commandedDegrees = degrees;
        }
    }

    private static double positionFor(double degrees, double right, double center, double left) {
        if (degrees == 0) {
            return center;
        }
        // 端点用炮台轴的实测角度，标定已经包含 1:2 齿轮传动。
        double limit = degrees < 0 ? Config.TURRET_RIGHT_DEGREES : Config.TURRET_LEFT_DEGREES;
        double endpoint = degrees < 0 ? right : left;
        return center + (degrees / limit) * (endpoint - center);
    }

    private boolean writeServoPosition(Servo servo, double position) {
        try {
            servo.setPosition(position);
            if (servo == primary) {
                primaryPosition = position;
            } else {
                secondaryPosition = position;
            }
            return true;
        } catch (RuntimeException error) {
            stableSinceNanos = 0;
            commandedDegrees = Double.NaN;
            setAimState(AimState.OUTPUT_FAILED);
            status += (servo == primary ? "（主）" : "（辅助）") + "：" + error.getMessage();
            return false;
        }
    }
}
