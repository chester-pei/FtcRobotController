package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 吸取子系统统一管理直流电机或连续旋转舵机的指令。 */
final class Intake {
    private final DcMotorSimple device;
    private final DcMotorSimple.Direction direction = Config.INTAKE_DIRECTION;

    private boolean ownsOutput;
    private boolean outputFailed;
    private double commandedPower = Double.NaN;
    private String status = "待机";

    Intake(DcMotorSimple device) {
        this.device = device;
        if (device == null || direction == null) {
            status = "请配置吸取执行器和方向";
        }
    }

    boolean isAvailable() {
        return device != null && direction != null && !outputFailed;
    }

    boolean setPower(double signedPower) {
        if (!Double.isFinite(signedPower) || Math.abs(signedPower) > 1) {
            if (stop()) {
                status = "吸取功率无效";
            }
            return false;
        }

        if (signedPower == 0) {
            return stop();
        }

        if (!isAvailable()) {
            return false;
        }

        try {
            if (!ownsOutput) {
                // 首次接受运行指令时才接管执行器，改方向前先置零。
                ownsOutput = true;
                device.setPower(0);
                commandedPower = 0;
                device.setDirection(direction);
            }

            if (signedPower != commandedPower) {
                device.setPower(signedPower);
                commandedPower = signedPower;
                status = "运行";
            }
            return true;
        } catch (RuntimeException exception) {
            outputFailed = true;
            commandedPower = Double.NaN;
            status = "吸取指令失败: " + exception.getMessage();
            stop();
            return false;
        }
    }

    boolean stop() {
        // 指令失败后仍保留输出所有权，允许再次尝试停止。
        if (ownsOutput && commandedPower != 0) {
            try {
                device.setPower(0);
                commandedPower = 0;
                if (!outputFailed) {
                    status = "已停止";
                }
            } catch (RuntimeException exception) {
                outputFailed = true;
                commandedPower = Double.NaN;
                status = "吸取停止失败: " + exception.getMessage();
            }
        }
        return isAvailable();
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("吸取", status);
        telemetry.addData("吸取功率下发值", "%.3f", commandedPower);
    }
}
