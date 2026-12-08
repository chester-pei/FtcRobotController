package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Servo;

/** Gate 舵机只由这一模块下发挡球或放球位。 */
final class Gate {
    private final Servo servo;
    private final boolean blockConfigured;
    private final boolean releaseConfigured;
    private String status = "等待挡球指令";
    private double commandedPosition = Double.NaN;

    Gate(Servo servo) {
        this.servo = servo;
        blockConfigured = servo != null && Config.isServoPosition(Config.GATE_BLOCK_POSITION);
        releaseConfigured = blockConfigured && Config.isServoPosition(Config.GATE_OPEN_POSITION)
                && Config.GATE_OPEN_POSITION != Config.GATE_BLOCK_POSITION;
    }

    boolean canRelease() {
        return releaseConfigured;
    }

    boolean isBlockingCommanded() {
        return commandedPosition == Config.GATE_BLOCK_POSITION;
    }

    boolean block() {
        if (!blockConfigured) {
            status = "请配置 Gate 舵机及挡球位";
            return false;
        }
        return command(Config.GATE_BLOCK_POSITION, "挡球");
    }

    boolean open() {
        if (!canRelease()) {
            status = "请校准不同的挡球位和放球位";
            return false;
        }
        return command(Config.GATE_OPEN_POSITION, "放球");
    }

    String status() {
        return status;
    }

    double commandedPosition() {
        return commandedPosition;
    }

    private boolean command(double position, String action) {
        if (commandedPosition == position) {
            return true;
        }
        try {
            servo.setPosition(position);
            commandedPosition = position;
            status = "已下发" + action + "位";
            return true;
        } catch (RuntimeException exception) {
            commandedPosition = Double.NaN;
            status = action + "指令失败: " + exception.getMessage();
            return false;
        }
    }
}
