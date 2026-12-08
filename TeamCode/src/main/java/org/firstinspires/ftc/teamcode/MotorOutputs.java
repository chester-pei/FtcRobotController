package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

final class MotorOutputs {
    private MotorOutputs() {
    }

    // 一台马达写零失败时继续下发其余马达，并把最后一个错误交给调用者。
    static RuntimeException stopAll(DcMotorSimple... motors) {
        RuntimeException failure = null;
        for (DcMotorSimple motor : motors) {
            try {
                motor.setPower(0);
            } catch (RuntimeException error) {
                failure = error;
            }
        }
        return failure;
    }
}
