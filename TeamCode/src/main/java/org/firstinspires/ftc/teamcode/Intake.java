package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 两台吸取马达共用一条收球、反转或送料指令，各自使用配置的安装方向。 */
final class Intake {
    private final DcMotorSimple[] motors;
    private final DcMotorSimple.Direction[] directions = {
            Config.INTAKE_DIRECTION, Config.INTAKE_SECONDARY_DIRECTION
    };

    private final double collectPower = validPower(Config.INTAKE_POWER) ? Config.INTAKE_POWER : 0;
    private final double feedPower = Double.isNaN(Config.SHOT_FEED_POWER)
            ? Config.INTAKE_POWER : Config.SHOT_FEED_POWER;
    private final boolean shotPowerConfigured = validPower(feedPower)
            && (Config.INTAKE_REVERSE_MS == 0
            || (Config.INTAKE_REVERSE_MS > 0 && validPower(Config.INTAKE_REVERSE_POWER)));
    private final boolean configured;
    private boolean ownsOutput;
    private boolean outputFailed;
    private double commandedPower = Double.NaN;
    private String status;

    Intake(DcMotorSimple primary, DcMotorSimple secondary) {
        motors = new DcMotorSimple[]{primary, secondary};
        configured = primary != null && secondary != null && directions[0] != null && directions[1] != null;
        status = configured ? "待机" : "请填写两台吸取马达的名称和方向";
    }

    boolean canFeed() {
        return configured && !outputFailed && shotPowerConfigured;
    }

    void collect(boolean requested) {
        if (requested && configured && !outputFailed && collectPower > 0) {
            move(collectPower);
        } else {
            stop();
        }
    }

    void reverseForShot() {
        move(-Config.INTAKE_REVERSE_POWER);
    }

    void feed() {
        move(feedPower);
    }

    // 发射状态机在受理请求时检查送料及短反转的配置。
    private void move(double signedPower) {
        if (!ownsOutput) {
            ownsOutput = true;
            for (int i = 0; i < motors.length; i++) {
                motors[i].setPower(0);
                motors[i].setDirection(directions[i]);
            }
            commandedPower = 0;
        }

        if (signedPower != commandedPower) {
            commandedPower = Double.NaN;
            for (DcMotorSimple motor : motors) {
                motor.setPower(signedPower);
            }
            commandedPower = signedPower;
            status = "运行";
        }
    }

    void stopForShot() {
        if (!stop()) {
            throw new IllegalStateException(status);
        }
    }

    boolean stop() {
        if (!ownsOutput || commandedPower == 0) {
            return true;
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
        return stopped;
    }

    private static boolean validPower(double power) {
        return power > 0 && power <= 1;
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("吸取", status);
        telemetry.addData("双吸取共用功率下发值", "%.3f", commandedPower);
    }
}
