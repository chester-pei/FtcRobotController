package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 用主马达编码器测飞轮轴转速，两台马达共用一个速度闭环和功率指令。 */
final class Flywheel {
    private final DcMotorEx primary;
    private final DcMotorEx secondary;
    private final PIDFCoefficients pidf = Config.FLYWHEEL_PIDF;
    private final boolean validGains;
    private final boolean configured;
    private final boolean readyCheckEnabled = Double.isFinite(Config.FLYWHEEL_READY_TOLERANCE_RPM)
            && Config.FLYWHEEL_READY_TOLERANCE_RPM >= 0 && Config.FLYWHEEL_READY_DWELL_MS >= 0;

    private String status;
    private boolean ownsOutputs;
    private boolean faulted;
    private double targetRpm;
    private double testPower;
    private double shaftRpm = Double.NaN;
    private double commandedPower = Double.NaN;
    private double integralPower;
    private double previousRpm;
    private long previousSampleNanos;
    private boolean ready;
    private boolean withinTolerance;
    private long withinToleranceSinceNanos;

    Flywheel(DcMotorEx primary, DcMotorEx secondary) {
        this.primary = primary;
        this.secondary = Config.FLYWHEEL_MOTOR_COUNT == 2 ? secondary : null;
        validGains = pidf != null && validGain(pidf.p) && validGain(pidf.i)
                && validGain(pidf.d) && validGain(pidf.f);
        String issue = configurationIssue();
        configured = issue == null;
        status = configured ? "待启动" : issue;
    }

    // 仅检查目标能否执行。ShotSequence 可以在停止吸取前调用。
    String targetIssue(double rpm) {
        if (faulted || !configured) {
            return status;
        }
        if (!positiveFinite(rpm)) {
            return "飞轮目标转速无效";
        }
        if (rpm > Config.FLYWHEEL_MAX_RPM) {
            return "飞轮目标转速超出上限";
        }
        return validGains ? null : "请配置飞轮轴 PIDF";
    }

    void setTargetRpm(double rpm) {
        if (rpm == 0) {
            stop();
            return;
        }
        String issue = targetIssue(rpm);
        if (issue != null) {
            stop();
            if (!faulted) {
                status = issue;
            }
            return;
        }

        if (rpm != targetRpm) {
            targetRpm = rpm;
            testPower = 0;
            resetReady();
            status = "共轴速度闭环";
        }
    }

    void setTestPower(double power) {
        if (faulted) {
            stop();
            return;
        }
        if (!configured) {
            return;
        }
        if (!positiveFinite(power) || power > 1) {
            stop();
            if (!faulted) {
                status = "请配置有效的飞轮测试功率";
            }
            return;
        }

        targetRpm = 0;
        testPower = power;
        resetReady();
        status = "固定功率测试";
    }

    void update() {
        if (!configured || faulted) {
            return;
        }

        boolean runningRequested = targetRpm > 0 || testPower > 0;
        try {
            if (runningRequested && !ownsOutputs) {
                ownsOutputs = true;
                configureMotor(primary, Config.FLYWHEEL_PRIMARY_DIRECTION);
                if (secondary != null) {
                    configureMotor(secondary, Config.FLYWHEEL_SECONDARY_DIRECTION);
                }
                commandedPower = 0;
            }

            // RUN_WITHOUT_ENCODER 下仍能读编码器。每轮只读取一次轴速。
            shaftRpm = primary.getVelocity() / Config.FLYWHEEL_PRIMARY_TICKS_PER_REV * 60;
            if (!Double.isFinite(shaftRpm)) {
                throw new IllegalStateException("轴速读数无效");
            }
            if (!runningRequested) {
                return;
            }
            if (testPower > 0) {
                if (shaftRpm >= Config.FLYWHEEL_MAX_RPM) {
                    throw new IllegalStateException("固定功率测试达到轴速上限");
                }
                writePower(testPower);
                return;
            }

            long now = System.nanoTime();
            writePower(calculatePower(now));
            updateReady(now);
        } catch (RuntimeException error) {
            shaftRpm = Double.NaN;
            status = "飞轮：" + error.getMessage();
            if (runningRequested) {
                faulted = true;
                stop();
            }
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
        testPower = 0;
        integralPower = 0;
        previousSampleNanos = 0;
        resetReady();
        if (!ownsOutputs) {
            return;
        }

        boolean primaryStopped = stopMotor(primary);
        boolean secondaryStopped = secondary == null || stopMotor(secondary);
        ownsOutputs = !primaryStopped || !secondaryStopped;
        commandedPower = ownsOutputs ? Double.NaN : 0;
        if (ownsOutputs) {
            faulted = true;
            status = "飞轮停止指令失败";
        } else if (!faulted) {
            status = "已下发零功率";
        }
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("飞轮", status);
        telemetry.addData("飞轮轴实测 (RPM)", "%.1f", shaftRpm);
        telemetry.addData("两台马达共用功率", "%.3f", commandedPower);
        if (testPower == 0) {
            telemetry.addData("飞轮轴目标/误差 (RPM)", "%.1f / %.1f", targetRpm, targetRpm - shaftRpm);
            telemetry.addData("飞轮轴到速", readyCheckEnabled ? (ready ? "是" : "否") : "未配置");
        }
        telemetry.addData("飞轮轴 PIDF", validGains ? pidf : "未填写或无效");
    }

    private double calculatePower(long now) {
        double error = targetRpm - shaftRpm;
        double power = pidf.f * targetRpm + pidf.p * error + integralPower;
        if (previousSampleNanos != 0 && now > previousSampleNanos) {
            double dt = (now - previousSampleNanos) / 1e9;
            // 对实测轴速做微分，目标转速改变时不会产生微分突跳。
            power -= pidf.d * (shaftRpm - previousRpm) / dt;
            // 输出范围是 [0, 1]。积分饱和时只允许向可用范围回退。
            double adjustment = Range.clip(pidf.i * error * dt,
                    Math.min(0, -power), Math.max(0, 1 - power));
            double nextIntegral = Range.clip(integralPower + adjustment, -1, 1);
            power += nextIntegral - integralPower;
            integralPower = nextIntegral;
        }
        if (!Double.isFinite(power)) {
            throw new IllegalStateException("飞轮 PIDF 输出无效");
        }
        previousRpm = shaftRpm;
        previousSampleNanos = now;
        return Range.clip(power, 0, 1);
    }

    private void writePower(double power) {
        if (power == commandedPower) {
            return;
        }
        primary.setPower(power);
        if (secondary != null) {
            secondary.setPower(power);
        }
        commandedPower = power;
    }

    private String configurationIssue() {
        int count = Config.FLYWHEEL_MOTOR_COUNT;
        if (count == 0) {
            return "飞轮未启用";
        }
        if (count != 1 && count != 2) {
            return "飞轮马达数量必须为 0、1 或 2";
        }
        if (primary == null || Config.FLYWHEEL_PRIMARY_DIRECTION == null
                || !positiveFinite(Config.FLYWHEEL_PRIMARY_TICKS_PER_REV)
                || !positiveFinite(Config.FLYWHEEL_MAX_RPM)) {
            return "请配置主马达、方向、轴每圈编码器计数和转速上限";
        }
        if (count == 2 && (secondary == null || Config.FLYWHEEL_SECONDARY_DIRECTION == null)) {
            return "请配置辅助马达和方向";
        }
        if (secondary != null && (primary == secondary
                || (primary.getController() != null && primary.getController() == secondary.getController()
                && primary.getPortNumber() == secondary.getPortNumber()))) {
            return "两台飞轮马达指向同一个电机端口";
        }
        return null;
    }

    private void updateReady(long now) {
        if (!readyCheckEnabled || shaftRpm <= 0
                || Math.abs(shaftRpm - targetRpm) > Config.FLYWHEEL_READY_TOLERANCE_RPM) {
            resetReady();
            return;
        }

        if (!withinTolerance) {
            withinTolerance = true;
            withinToleranceSinceNanos = now;
        }
        ready = now - withinToleranceSinceNanos >= Config.FLYWHEEL_READY_DWELL_MS * 1_000_000L;
    }

    private void resetReady() {
        ready = false;
        withinTolerance = false;
    }

    private static void configureMotor(DcMotorEx motor, DcMotorSimple.Direction direction) {
        motor.setPower(0);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private static boolean stopMotor(DcMotorEx motor) {
        try {
            motor.setPower(0);
            return true;
        } catch (RuntimeException error) {
            return false;
        }
    }

    private static boolean positiveFinite(double value) {
        return Double.isFinite(value) && value > 0;
    }

    private static boolean validGain(double value) {
        return Double.isFinite(value) && value >= 0;
    }
}
