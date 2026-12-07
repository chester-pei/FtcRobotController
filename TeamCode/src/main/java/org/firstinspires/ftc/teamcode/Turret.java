package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Servo;

final class Turret {
    private enum Mode { AUTO, FORWARD_LOCK }

    private final Servo servo;
    private Mode mode = Mode.AUTO;
    private boolean ready;
    private boolean outputFailed;
    private double commandedPosition = Double.NaN;
    private long lastUpdateNanos;
    private String status = "等待炮台指令";

    Turret(Servo servo) {
        this.servo = servo;
    }

    void startMatch() {
        mode = Mode.AUTO;
        ready = hasCalibratedPath() && hasCalibrationAngles();
        status = ready ? "等待有效目标角" : "请校准炮台舵机、角度和限位";
    }

    void updateMatch(boolean toggleFrontLock, double targetDegrees) {
        if (toggleFrontLock) {
            mode = mode == Mode.AUTO ? Mode.FORWARD_LOCK : Mode.AUTO;
        }
        if (!ready || outputFailed) {
            return;
        }
        if (mode == Mode.FORWARD_LOCK) {
            status = "回正固定";
            moveToward(Config.TURRET_CENTER_POSITION);
            return;
        }
        if (!Double.isFinite(targetDegrees)) {
            status = "目标角无效，保持上一条舵机指令";
            lastUpdateNanos = System.nanoTime();
            return;
        }
        if (targetDegrees < Config.TURRET_RIGHT_DEGREES
                || targetDegrees > Config.TURRET_LEFT_DEGREES) {
            status = "目标超出炮台限位，请调整车身朝向";
            lastUpdateNanos = System.nanoTime();
            return;
        }

        status = "自动瞄准";
        double endpointDegrees = targetDegrees < 0
                ? Config.TURRET_RIGHT_DEGREES : Config.TURRET_LEFT_DEGREES;
        double endpointPosition = targetDegrees < 0
                ? Config.TURRET_RIGHT_POSITION : Config.TURRET_LEFT_POSITION;
        double position = Config.TURRET_CENTER_POSITION
                + (targetDegrees / endpointDegrees) * (endpointPosition - Config.TURRET_CENTER_POSITION);
        moveToward(position);
    }

    void tuneCenter() {
        if (outputFailed) {
            return;
        }
        if (servo == null || !Config.isServoPosition(Config.TURRET_CENTER_POSITION)) {
            status = "请填写炮台舵机名和已确认安全的正前方位置";
            return;
        }
        status = "测试正前方";
        if (!Double.isFinite(commandedPosition)) {
            writePosition(Config.TURRET_CENTER_POSITION);
        }
    }

    void tuneLimit(boolean leftLimit) {
        if (outputFailed) {
            return;
        }
        if (!hasCalibratedPath()) {
            status = "请填写已确认安全的两个端点、正前方及指令变化率";
            return;
        }
        status = leftLimit ? "测试左端" : "测试右端";
        moveToward(leftLimit ? Config.TURRET_LEFT_POSITION : Config.TURRET_RIGHT_POSITION);
    }

    String status() {
        return mode + " · " + status;
    }

    double commandedPosition() {
        return commandedPosition;
    }

    private boolean hasCalibratedPath() {
        double right = Config.TURRET_RIGHT_POSITION;
        double left = Config.TURRET_LEFT_POSITION;
        double center = Config.TURRET_CENTER_POSITION;
        return servo != null && Config.isServoPosition(right) && Config.isServoPosition(left)
                && Config.isServoPosition(center) && center > Math.min(right, left)
                && center < Math.max(right, left)
                && Double.isFinite(Config.TURRET_POSITION_PER_SECOND)
                && Config.TURRET_POSITION_PER_SECOND > 0 && Config.TURRET_POSITION_PER_SECOND <= 1;
    }

    private boolean hasCalibrationAngles() {
        return Double.isFinite(Config.TURRET_RIGHT_DEGREES)
                && Double.isFinite(Config.TURRET_LEFT_DEGREES)
                && Config.TURRET_RIGHT_DEGREES >= -180 && Config.TURRET_RIGHT_DEGREES < 0
                && Config.TURRET_LEFT_DEGREES > 0 && Config.TURRET_LEFT_DEGREES <= 180;
    }

    private void moveToward(double desiredPosition) {
        long now = System.nanoTime();
        if (!Double.isFinite(commandedPosition)) {
            // 首次输出前无法知道实物角度，从已标定的正前方指令开始。
            writePosition(Config.TURRET_CENTER_POSITION);
        } else {
            double step = Config.TURRET_POSITION_PER_SECOND
                    * Math.min(0.1, Math.max(0, (now - lastUpdateNanos) * 1e-9));
            double difference = desiredPosition - commandedPosition;
            double next = commandedPosition + Math.copySign(Math.min(step, Math.abs(difference)), difference);
            if (next != commandedPosition) {
                writePosition(next);
            }
        }
        lastUpdateNanos = now;
    }

    private void writePosition(double position) {
        try {
            servo.setPosition(position);
            commandedPosition = position;
        } catch (RuntimeException exception) {
            outputFailed = true;
            status = "舵机指令失败: " + exception.getMessage();
        }
    }
}
