package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Servo;

/** Gate 舵机只由这一模块下发挡球或放球位。 */
final class Gate {
    private final Servo servo;
    private final boolean blockConfigured;
    private final boolean releaseConfigured;
    private String status;
    private double commandedPosition = Double.NaN;

    Gate(Servo servo) {
        this.servo = servo;
        blockConfigured = servo != null && Config.isServoPosition(Config.GATE_BLOCK_POSITION);
        releaseConfigured = blockConfigured && Config.isServoPosition(Config.GATE_OPEN_POSITION)
                && Config.GATE_OPEN_POSITION != Config.GATE_BLOCK_POSITION;
        status = blockConfigured ? "等待挡球指令" : "请配置 Gate 舵机及挡球位";
    }

    boolean canBlock() {
        return blockConfigured;
    }

    boolean canRelease() {
        return releaseConfigured;
    }

    boolean isBlockingCommanded() {
        return commandedPosition == Config.GATE_BLOCK_POSITION;
    }

    void block() {
        if (blockConfigured) {
            command(Config.GATE_BLOCK_POSITION, "挡球");
        }
    }

    void open() {
        if (releaseConfigured) {
            command(Config.GATE_OPEN_POSITION, "放球");
        } else {
            status = "请校准不同的挡球位和放球位";
        }
    }

    String status() {
        return status;
    }

    double commandedPosition() {
        return commandedPosition;
    }

    private void command(double position, String action) {
        if (commandedPosition == position) {
            return;
        }
        // 写入失败时，STOP 仍会尝试下发挡球位。
        commandedPosition = Double.NaN;
        servo.setPosition(position);
        commandedPosition = position;
        status = "已下发" + action + "位";
    }
}
