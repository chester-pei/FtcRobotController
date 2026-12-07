package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.commands.core.LynxSetMotorTargetVelocityCommand;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 统一管理一台或两台飞轮电机的速度指令和就绪状态。 */
final class Flywheel {
    private final DcMotorEx first;
    private final DcMotorEx second;
    private final boolean configured;
    private final boolean readyCheckEnabled = Double.isFinite(Config.FLYWHEEL_READY_TOLERANCE_RPM)
            && Config.FLYWHEEL_READY_TOLERANCE_RPM >= 0 && Config.FLYWHEEL_READY_DWELL_MS >= 0;

    private String status;
    private boolean ownsOutputs;
    private boolean faulted;
    private double targetRpm;
    private double firstRpm = Double.NaN;
    private double secondRpm = Double.NaN;
    private boolean ready;
    private boolean withinTolerance;
    private long withinToleranceSinceNanos;

    Flywheel(DcMotorEx first, DcMotorEx second) {
        this.first = first;
        this.second = Config.FLYWHEEL_MOTOR_COUNT == 2 ? second : null;
        String issue = configurationIssue();
        configured = issue == null;
        status = configured ? "待启动" : issue;
    }

    void setTargetRpm(double rpm) {
        if (rpm == 0 || faulted) {
            stop();
            return;
        }
        if (!configured) {
            return;
        }

        double firstTicks = toTicksPerSecond(rpm, Config.FLYWHEEL_PRIMARY_TICKS_PER_REV);
        double secondTicks = second == null
                ? 0 : toTicksPerSecond(rpm, Config.FLYWHEEL_SECONDARY_TICKS_PER_REV);
        if (!Double.isFinite(rpm) || rpm <= 0 || rpm > Config.FLYWHEEL_MAX_RPM
                || !validTargetTicks(firstTicks)
                || (second != null && !validTargetTicks(secondTicks))) {
            stop();
            if (!faulted) {
                status = "拒绝飞轮目标转速，请核对上限和编码器分辨率";
            }
            return;
        }
        if (rpm == targetRpm) {
            return;
        }

        boolean starting = !ownsOutputs;
        ownsOutputs = true;
        try {
            if (starting) {
                configureMotor(first, Config.FLYWHEEL_PRIMARY_DIRECTION);
                if (second != null) {
                    configureMotor(second, Config.FLYWHEEL_SECONDARY_DIRECTION);
                }
            }
            first.setVelocity(firstTicks);
            if (second != null) {
                second.setVelocity(secondTicks);
            }
            targetRpm = rpm;
            resetReady();
            status = "已下发目标转速";
        } catch (RuntimeException error) {
            markFault("飞轮控制故障", error);
            stop();
        }
    }

    void update() {
        firstRpm = Double.NaN;
        secondRpm = Double.NaN;
        if (!configured) {
            return;
        }

        try {
            firstRpm = toRpm(first.getVelocity(), Config.FLYWHEEL_PRIMARY_TICKS_PER_REV);
            if (second != null) {
                secondRpm = toRpm(second.getVelocity(), Config.FLYWHEEL_SECONDARY_TICKS_PER_REV);
            }
            if (!Double.isFinite(firstRpm) || (second != null && !Double.isFinite(secondRpm))) {
                markFault("飞轮编码器读数无效", null);
                return;
            }
            updateReady();
        } catch (RuntimeException error) {
            markFault("飞轮编码器读取故障", error);
        }
    }

    boolean isRunningAtTarget(double rpm) {
        return rpm > 0 && ownsOutputs && !faulted && targetRpm == rpm;
    }

    boolean isReadyFor(double rpm) {
        return isRunningAtTarget(rpm) && ready;
    }

    void stop() {
        targetRpm = 0;
        resetReady();
        if (!ownsOutputs) {
            return;
        }

        boolean firstStopped = stopMotor(first);
        boolean secondStopped = second == null || stopMotor(second);
        ownsOutputs = !firstStopped || !secondStopped;
        if (ownsOutputs) {
            markFault("飞轮停止指令发送失败", null);
        } else if (!faulted) {
            status = "已下发停止：零功率 / FLOAT";
        }
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("飞轮", status);
        telemetry.addData("飞轮目标 (RPM)", "%.1f", targetRpm);
        telemetry.addData("飞轮 1 实测 (RPM)", "%.1f", firstRpm);
        if (Config.FLYWHEEL_MOTOR_COUNT == 2) {
            telemetry.addData("飞轮 2 实测 (RPM)", "%.1f", secondRpm);
        }
        telemetry.addData("飞轮到速", readyCheckEnabled ? (ready ? "是" : "否") : "未配置");
    }

    private String configurationIssue() {
        int count = Config.FLYWHEEL_MOTOR_COUNT;
        if (count == 0) {
            return "飞轮未启用";
        }
        if (count != 1 && count != 2) {
            return "飞轮电机数量必须为 0、1 或 2";
        }
        if (first == null || Config.FLYWHEEL_PRIMARY_DIRECTION == null
                || !positiveFinite(Config.FLYWHEEL_PRIMARY_TICKS_PER_REV)
                || !positiveFinite(Config.FLYWHEEL_MAX_RPM)) {
            return "请配置飞轮 1、方向、编码器分辨率和转速上限";
        }
        if (count == 2 && (second == null || Config.FLYWHEEL_SECONDARY_DIRECTION == null
                || !positiveFinite(Config.FLYWHEEL_SECONDARY_TICKS_PER_REV))) {
            return "请配置飞轮 2、方向和编码器分辨率";
        }
        if (second != null && (first == second
                || (first.getController() != null && first.getController() == second.getController()
                && first.getPortNumber() == second.getPortNumber()))) {
            return "两台飞轮指向同一个电机端口";
        }
        return null;
    }

    private void updateReady() {
        if (!readyCheckEnabled || faulted || targetRpm == 0 || !atTarget(firstRpm)
                || (second != null && !atTarget(secondRpm))) {
            resetReady();
            return;
        }

        long now = System.nanoTime();
        if (!withinTolerance) {
            withinTolerance = true;
            withinToleranceSinceNanos = now;
        }
        ready = now - withinToleranceSinceNanos >= Config.FLYWHEEL_READY_DWELL_MS * 1_000_000L;
    }

    private boolean atTarget(double actualRpm) {
        return actualRpm > 0 && Math.abs(actualRpm - targetRpm) <= Config.FLYWHEEL_READY_TOLERANCE_RPM;
    }

    private void resetReady() {
        ready = false;
        withinTolerance = false;
    }

    private void markFault(String message, RuntimeException error) {
        // 未启动时仍可继续读状态。运行中故障由下一轮控制或 Stop 停机并锁定。
        if (ownsOutputs || faulted) {
            faulted = true;
        }
        resetReady();
        status = error == null ? message : message + "：" + error;
    }

    private static void configureMotor(DcMotorEx motor, DcMotorSimple.Direction direction) {
        motor.setPower(0);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private static boolean stopMotor(DcMotorEx motor) {
        boolean success = true;
        // 速度指令不会更新 Hub 的功率缓存，因此停机时明确下发零速度。
        try {
            motor.setVelocity(0);
        } catch (RuntimeException error) {
            success = false;
        }
        boolean zeroPowerSent = true;
        try {
            motor.setPower(0);
        } catch (RuntimeException error) {
            zeroPowerSent = false;
            success = false;
        }
        try {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        } catch (RuntimeException error) {
            success = false;
        }
        if (zeroPowerSent) {
            // 退出速度环。Hub 切换模式时会在开环模式下重新下发当前的零功率。
            try {
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            } catch (RuntimeException error) {
                success = false;
            }
        }
        return success;
    }

    private static double toTicksPerSecond(double rpm, double ticksPerRev) {
        return rpm / 60 * ticksPerRev;
    }

    private static double toRpm(double ticksPerSecond, double ticksPerRev) {
        return ticksPerSecond / ticksPerRev * 60;
    }

    private static boolean validTargetTicks(double ticksPerSecond) {
        return ticksPerSecond >= 0.5
                && ticksPerSecond <= LynxSetMotorTargetVelocityCommand.apiVelocityLast;
    }

    private static boolean positiveFinite(double value) {
        return Double.isFinite(value) && value > 0;
    }
}
