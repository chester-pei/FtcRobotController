package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 独立控制 Scoop 位置舵机并显示最近的指令。 */
final class Scoop {
    private final Servo servo;
    private final boolean configured;
    private double commandedPosition = Double.NaN;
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
        command(commandedPosition != Config.SCOOP_DEPLOYED_POSITION);
    }

    void command(boolean deploy) {
        double next = deploy ? Config.SCOOP_DEPLOYED_POSITION : Config.SCOOP_RETRACTED_POSITION;
        if (!configured || next == commandedPosition) {
            return;
        }
        servo.setPosition(next);
        commandedPosition = next;
        status = deploy ? "已下发取球位" : "已下发收回位";
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Scoop", status);
        telemetry.addData("Scoop 舵机下发值", "%.4f", commandedPosition);
    }
}
