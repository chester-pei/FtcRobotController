package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.Collections;
import java.util.IdentityHashMap;
import java.util.Set;

/** 四轮麦克纳姆底盘。正向输入分别为向前、向左、逆时针。 */
final class Drive {
    private final DcMotor[] motors;
    private final DcMotorSimple.Direction[] directions = {
            Config.FRONT_LEFT_DIRECTION, Config.FRONT_RIGHT_DIRECTION,
            Config.BACK_LEFT_DIRECTION, Config.BACK_RIGHT_DIRECTION
    };

    private boolean ready;
    private boolean ownsOutputs;
    private String status = "等待开始";

    Drive(Hardware hardware) {
        motors = new DcMotor[]{hardware.frontLeft, hardware.frontRight,
                hardware.backLeft, hardware.backRight};
    }

    void start() {
        Set<DcMotor> devices = Collections.newSetFromMap(new IdentityHashMap<DcMotor, Boolean>());
        for (int i = 0; i < motors.length; i++) {
            if (motors[i] == null || directions[i] == null || !devices.add(motors[i])) {
                status = "请核对四轮名称、映射和方向";
                return;
            }
        }
        if (!Double.isFinite(Config.DRIVE_MAX_POWER)
                || Config.DRIVE_MAX_POWER <= 0 || Config.DRIVE_MAX_POWER > 1) {
            status = "底盘功率上限无效";
            return;
        }

        ownsOutputs = true;
        try {
            for (int i = 0; i < motors.length; i++) {
                DcMotor motor = motors[i];
                motor.setPower(0);
                motor.setDirection(directions[i]);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
            ready = true;
            status = "就绪";
        } catch (RuntimeException exception) {
            fail("初始化", exception);
        }
    }

    void drive(double forward, double left, double counterclockwise) {
        if (!ready) {
            return;
        }
        if (!Double.isFinite(forward) || !Double.isFinite(left) || !Double.isFinite(counterclockwise)) {
            ready = false;
            stop();
            status = "驾驶输入无效，输出已取消";
            return;
        }

        double normalizer = Math.max(1, Math.abs(forward) + Math.abs(left) + Math.abs(counterclockwise));
        double scale = Config.DRIVE_MAX_POWER / normalizer;
        try {
            motors[0].setPower((forward - left - counterclockwise) * scale);
            motors[1].setPower((forward + left + counterclockwise) * scale);
            motors[2].setPower((forward + left - counterclockwise) * scale);
            motors[3].setPower((forward - left + counterclockwise) * scale);
        } catch (RuntimeException exception) {
            fail("输出", exception);
        }
    }

    void stop() {
        ready = false;
        if (!ownsOutputs) {
            return;
        }
        ownsOutputs = false;
        for (DcMotor motor : motors) {
            try {
                motor.setPower(0);
            } catch (RuntimeException exception) {
                ownsOutputs = true;
                status = "停车输出异常: " + exception.getMessage();
            }
        }
    }

    String status() {
        return status;
    }

    private void fail(String operation, RuntimeException exception) {
        status = operation + "失败: " + exception.getMessage();
        stop();
    }
}
