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
            && Config.FLYWHEEL_READY_TOLERANCE_RPM > 0;

    private String status;
    private boolean ownsOutputs;
    private double targetRpm;
    private double shaftRpm = Double.NaN;
    private double commandedPower = Double.NaN;
    private double integralPower;
    private double previousRpm;
    private long previousSampleNanos;

    Flywheel(DcMotorEx primary, DcMotorEx secondary) {
        this.primary = primary;
        this.secondary = secondary;
        validGains = pidf != null && validGain(pidf.p) && validGain(pidf.i)
                && validGain(pidf.d) && validGain(pidf.f);
        configured = primary != null && secondary != null
                && Config.FLYWHEEL_PRIMARY_DIRECTION != null && Config.FLYWHEEL_SECONDARY_DIRECTION != null
                && positiveFinite(Config.FLYWHEEL_PRIMARY_TICKS_PER_REV) && positiveFinite(Config.FLYWHEEL_MAX_RPM);
        status = configured ? "待启动" : "请配置两台飞轮马达、方向、轴每圈编码器计数和转速上限";
    }

    String trySetTargetRpm(double rpm) {
        if (!configured) {
            return status;
        }
        if (!(rpm > 0 && rpm <= Config.FLYWHEEL_MAX_RPM)) {
            return "飞轮目标转速须为正且不超过上限";
        }
        if (!validGains) {
            return "请配置飞轮轴 PIDF";
        }
        targetRpm = rpm;
        status = "共轴速度闭环";
        return null;
    }

    double targetRpm() {
        return targetRpm;
    }

    void setTargetRpm(double rpm) {
        if (rpm == 0) {
            stop();
        } else if (rpm != targetRpm) {
            String issue = trySetTargetRpm(rpm);
            if (issue != null) {
                stop(issue);
            }
        }
    }

    void update() {
        if (!configured) {
            return;
        }
        boolean running = targetRpm > 0;
        if (running && !ownsOutputs) {
            ownsOutputs = true;
            configureMotor(primary, Config.FLYWHEEL_PRIMARY_DIRECTION);
            configureMotor(secondary, Config.FLYWHEEL_SECONDARY_DIRECTION);
            commandedPower = 0;
        }

        // RUN_WITHOUT_ENCODER 下仍能读编码器。每轮只读取一次轴速。
        shaftRpm = primary.getVelocity() / Config.FLYWHEEL_PRIMARY_TICKS_PER_REV * 60;
        if (running) {
            writePower(calculatePower(System.nanoTime()));
        }
    }

    boolean hasReadyCalibration() {
        return readyCheckEnabled;
    }

    boolean isReady() {
        return readyCheckEnabled && targetRpm > 0 && shaftRpm > 0
                && Math.abs(shaftRpm - targetRpm) <= Config.FLYWHEEL_READY_TOLERANCE_RPM;
    }

    void stop() {
        stop(ownsOutputs ? "已下发零功率" : status);
    }

    private void stop(String stopStatus) {
        targetRpm = 0;
        integralPower = 0;
        previousSampleNanos = 0;
        if (!ownsOutputs) {
            status = stopStatus;
            return;
        }

        boolean primaryStopped = stopMotor(primary);
        boolean secondaryStopped = stopMotor(secondary);
        ownsOutputs = !primaryStopped || !secondaryStopped;
        commandedPower = ownsOutputs ? Double.NaN : 0;
        status = ownsOutputs ? "飞轮停止指令失败" : stopStatus;
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("飞轮", status);
        telemetry.addData("飞轮轴实测 (RPM)", "%.1f", shaftRpm);
        telemetry.addData("两台马达共用功率", "%.3f", commandedPower);
        telemetry.addData("飞轮轴目标/误差 (RPM)", "%.1f / %.1f", targetRpm, targetRpm - shaftRpm);
        telemetry.addData("飞轮轴到速", readyCheckEnabled ? (isReady() ? "是" : "否") : "未配置");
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
        secondary.setPower(power);
        commandedPower = power;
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
