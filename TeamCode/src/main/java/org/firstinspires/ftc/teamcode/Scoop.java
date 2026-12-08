package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 独立控制 Scoop 位置舵机，运动状态按实测时间估计。 */
final class Scoop {
    private final Servo servo;
    private final boolean configured;
    private boolean deployed;
    private boolean faulted;
    private double commandedPosition = Double.NaN;
    private long commandedAtNanos;
    private String status;

    Scoop(Servo servo) {
        this.servo = servo;
        configured = servo != null
                && Config.isServoPosition(Config.SCOOP_RETRACTED_POSITION)
                && Config.isServoPosition(Config.SCOOP_DEPLOYED_POSITION)
                && Config.SCOOP_RETRACTED_POSITION != Config.SCOOP_DEPLOYED_POSITION;
        status = configured ? "等待指令" : "请配置 Scoop 舵机和两个不同的位置";
    }

    void startMatch() {
        command(false);
    }

    void toggle() {
        command(!deployed);
    }

    void command(boolean deploy) {
        if (!configured || faulted) {
            return;
        }
        double next = deploy ? Config.SCOOP_DEPLOYED_POSITION : Config.SCOOP_RETRACTED_POSITION;
        if (next == commandedPosition) {
            return;
        }
        try {
            servo.setPosition(next);
            commandedPosition = next;
            deployed = deploy;
            commandedAtNanos = System.nanoTime();
        } catch (RuntimeException error) {
            faulted = true;
            commandedPosition = Double.NaN;
            status = "Scoop 舵机输出失败：" + error.getMessage();
        }
    }

    void addTelemetry(Telemetry telemetry) {
        if (Double.isFinite(commandedPosition)) {
            long delay = deployed ? Config.SCOOP_DEPLOY_MS : Config.SCOOP_RETRACT_MS;
            String destination = deployed ? "取球位" : "收回位";
            if (delay <= 0) {
                status = "已命令" + destination + "，等待标定耗时";
            } else if ((System.nanoTime() - commandedAtNanos) / 1_000_000L < delay) {
                status = "移动至" + destination;
            } else {
                status = "估计已到" + destination;
            }
        }
        telemetry.addData("Scoop", status);
        telemetry.addData("Scoop 舵机下发值", "%.4f", commandedPosition);
    }
}
