package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Servo;

/** 第一版只提供挡球位。挡球位测试和比赛走同一条控制路径。 */
final class Gate {
    private final Servo servo;
    private String status = "等待挡球指令";
    private double commandedPosition = Double.NaN;

    Gate(Servo servo) {
        this.servo = servo;
    }

    void block() {
        if (servo == null || !Config.isServoPosition(Config.GATE_BLOCK_POSITION)) {
            status = "请配置 Gate 舵机及挡球位";
            return;
        }
        try {
            servo.setPosition(Config.GATE_BLOCK_POSITION);
            commandedPosition = Config.GATE_BLOCK_POSITION;
            status = "已下发挡球位";
        } catch (RuntimeException exception) {
            status = "挡球指令失败: " + exception.getMessage();
        }
    }

    String status() {
        return status;
    }

    double commandedPosition() {
        return commandedPosition;
    }
}
