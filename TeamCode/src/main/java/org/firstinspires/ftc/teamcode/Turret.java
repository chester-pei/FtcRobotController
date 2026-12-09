package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Servo;

final class Turret {
    private enum Mode { AUTO, FORWARD_LOCK }
    private enum UnwindPhase { NONE, RETURNING_TO_CENTER, REAIMING }

    enum AimState {
        NOT_CONFIGURED("请校准双舵机炮台、机械角度和限位", true),
        FORWARD_LOCKED("炮台回正固定", true),
        INVALID_TARGET("定位或瞄准目标无效", false),
        OUT_OF_RANGE("目标角超出炮台机械范围", true),
        UNWINDING("炮台解缠回转或重新瞄准", true),
        ALIGNING("炮台指令角尚未进入容差", false),
        TRACKING("炮台指令角已进入容差", false);

        final String description;
        final boolean cancelsShot;

        AimState(String description, boolean cancelsShot) {
            this.description = description;
            this.cancelsShot = cancelsShot;
        }

        boolean isTracking() {
            return this == TRACKING;
        }
    }

    private final Servo primary;
    private final Servo secondary;
    private Mode mode = Mode.AUTO;
    private UnwindPhase unwindPhase = UnwindPhase.NONE;
    private AimState aimState = AimState.NOT_CONFIGURED;
    private final boolean pairConfigured;
    private double commandedDegrees = Double.NaN;
    private double primaryPosition = Double.NaN;
    private double secondaryPosition = Double.NaN;
    private long lastUpdateNanos;
    private String status = "等待炮台指令";

    Turret(Servo primary, Servo secondary) {
        this.primary = primary;
        this.secondary = secondary;
        pairConfigured = hasCalibratedPath();
    }

    void startMatch() {
        if (!pairConfigured) {
            return;
        }
        mode = Mode.AUTO;
        unwindPhase = UnwindPhase.NONE;
        writePair(0);
        lastUpdateNanos = System.nanoTime();
    }

    void updateMatch(boolean toggleFrontLock, double targetDegrees) {
        if (toggleFrontLock) {
            mode = mode == Mode.AUTO ? Mode.FORWARD_LOCK : Mode.AUTO;
        }
        if (!pairConfigured) {
            return;
        }

        // 瞄准解算将正后方归一为 -180°。左端能到 +180° 时也可用等效角。
        if (targetDegrees == -180 && Config.TURRET_LEFT_DEGREES == 180
                && (Config.TURRET_RIGHT_DEGREES > -180 || commandedDegrees > 0)) {
            targetDegrees = 180;
        }
        long now = System.nanoTime();
        if (unwindPhase == UnwindPhase.RETURNING_TO_CENTER) {
            moveToward(0, now);
            if (commandedDegrees == 0) {
                unwindPhase = UnwindPhase.REAIMING;
            }
        } else if (mode == Mode.FORWARD_LOCK) {
            setAimState(AimState.FORWARD_LOCKED);
            moveToward(0, now);
        } else if (!Double.isFinite(targetDegrees)) {
            holdPosition(AimState.INVALID_TARGET, now);
        } else if (targetDegrees < Config.TURRET_RIGHT_DEGREES || targetDegrees > Config.TURRET_LEFT_DEGREES) {
            holdPosition(AimState.OUT_OF_RANGE, now);
        } else if (Math.abs(targetDegrees - commandedDegrees) > 180) {
            // 短路径会穿过炮台后方软限位。先经过线缆中位，再重新读取瞄准目标。
            unwindPhase = UnwindPhase.RETURNING_TO_CENTER;
            holdPosition(AimState.UNWINDING, now);
        } else {
            moveToward(targetDegrees, now);
            if (Math.abs(commandedDegrees - targetDegrees) <= Config.TURRET_AIM_TOLERANCE_DEGREES) {
                unwindPhase = UnwindPhase.NONE;
                setAimState(AimState.TRACKING);
            } else {
                setAimState(unwindPhase == UnwindPhase.REAIMING ? AimState.UNWINDING : AimState.ALIGNING);
            }
        }
    }

    void runTuning(Config.TuningTest test) {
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
        writeServoPosition(servo, center);
    }

    private void tuneCenter() {
        if (primary == null || secondary == null || !Config.isServoPosition(Config.TURRET_CENTER_POSITION)
                || !Config.isServoPosition(Config.TURRET_SECONDARY_CENTER_POSITION)) {
            status = "请填写两只舵机名称和已确认的正前方指令";
            return;
        }
        status = "双舵机正前方测试";
        writePair(0);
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
                && Config.TURRET_AIM_TOLERANCE_DEGREES > 0 && Config.TURRET_AIM_TOLERANCE_DEGREES < 180
                && Double.isFinite(Config.TURRET_DEGREES_PER_SECOND) && Config.TURRET_DEGREES_PER_SECOND > 0;
    }

    private static boolean validPositions(double right, double center, double left) {
        return Config.isServoPosition(right) && Config.isServoPosition(left)
                && center > Math.min(right, left)
                && center < Math.max(right, left);
    }

    private void holdPosition(AimState state, long now) {
        lastUpdateNanos = now;
        setAimState(state);
    }

    private void setAimState(AimState state) {
        aimState = state;
        status = state.description;
    }

    private void moveToward(double targetDegrees, long now) {
        if (!Double.isFinite(commandedDegrees)) {
            // 独立端点测试的第一条轴角指令是正前方。
            writePair(0);
        } else {
            double dt = Math.min(.1, Math.max(0, (now - lastUpdateNanos) * 1e-9));
            double step = Config.TURRET_DEGREES_PER_SECOND * dt;
            double difference = targetDegrees - commandedDegrees;
            double next = Math.abs(difference) <= step
                    ? targetDegrees : commandedDegrees + Math.copySign(step, difference);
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
        writeServoPosition(primary, first);
        writeServoPosition(secondary, second);
        commandedDegrees = degrees;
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

    private void writeServoPosition(Servo servo, double position) {
        servo.setPosition(position);
        if (servo == primary) {
            primaryPosition = position;
        } else {
            secondaryPosition = position;
        }
    }
}
