package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 两台吸取马达共用一条收球、反转或送料指令，各自使用配置的安装方向。 */
final class Intake {
    private final DcMotorSimple[] motors;
    private final DcMotorSimple.Direction[] directions = {
            Config.INTAKE_DIRECTION, Config.INTAKE_SECONDARY_DIRECTION
    };

    private boolean ownsOutput;
    private boolean outputFailed;
    private double commandedPower = Double.NaN;
    private String status = "待机";

    Intake(DcMotorSimple primary, DcMotorSimple secondary) {
        motors = new DcMotorSimple[]{primary, secondary};
        if (!isAvailable()) {
            status = "请填写两台吸取马达的名称和方向";
        }
    }

    boolean isAvailable() {
        return motors[0] != null && motors[1] != null
                && directions[0] != null && directions[1] != null && !outputFailed;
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
                // 第一次运行才接管两台马达，各自先置零再设置安装方向。
                ownsOutput = true;
                for (int i = 0; i < motors.length; i++) {
                    motors[i].setPower(0);
                    motors[i].setDirection(directions[i]);
                }
                commandedPower = 0;
            }

            if (signedPower != commandedPower) {
                for (DcMotorSimple motor : motors) {
                    motor.setPower(signedPower);
                }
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
        if (!ownsOutput || commandedPower == 0) {
            return isAvailable();
        }
        // 即使一台的停止指令失败，也要给另一台下发零功率。
        boolean stopped = true;
        for (DcMotorSimple motor : motors) {
            try {
                motor.setPower(0);
            } catch (RuntimeException exception) {
                stopped = false;
                outputFailed = true;
                status = "吸取停止失败: " + exception.getMessage();
            }
        }
        commandedPower = stopped ? 0 : Double.NaN;
        if (!outputFailed) {
            status = "已停止";
        }
        return isAvailable();
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("吸取", status);
        telemetry.addData("双吸取共用功率下发值", "%.3f", commandedPower);
    }
}
