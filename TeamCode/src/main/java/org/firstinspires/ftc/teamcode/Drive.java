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
        if (!(Config.DRIVE_MAX_POWER > 0 && Config.DRIVE_MAX_POWER <= 1)) {
            status = "底盘功率上限无效";
            return;
        }

        ownsOutputs = true;
        for (int i = 0; i < motors.length; i++) {
            DcMotor motor = motors[i];
            motor.setPower(0);
            motor.setDirection(directions[i]);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        ready = true;
        status = "就绪";
    }

    void drive(double forward, double left, double counterclockwise) {
        if (!ready) {
            return;
        }
        double magnitude = Math.abs(forward) + Math.abs(left) + Math.abs(counterclockwise);
        if (!Double.isFinite(magnitude)) {
            writeMecanumPower(0, 0, 0);
            status = "本轮驾驶输入无效，已归零";
            return;
        }

        double scale = Config.DRIVE_MAX_POWER / Math.max(1, magnitude);
        writeMecanumPower(forward * scale, left * scale, counterclockwise * scale);
        status = "就绪";
    }

    void driveFieldRelative(double fieldX, double fieldY, double counterclockwise, double headingRadians) {
        double cos = Math.cos(headingRadians);
        double sin = Math.sin(headingRadians);
        drive(cos * fieldX + sin * fieldY, -sin * fieldX + cos * fieldY, counterclockwise);
    }

    private void writeMecanumPower(double forward, double left, double counterclockwise) {
        motors[0].setPower(forward - left - counterclockwise);
        motors[1].setPower(forward + left + counterclockwise);
        motors[2].setPower(forward + left - counterclockwise);
        motors[3].setPower(forward - left + counterclockwise);
    }

    void stop() {
        ready = false;
        if (!ownsOutputs) {
            return;
        }
        RuntimeException failure = MotorOutputs.stopAll(motors);
        ownsOutputs = failure != null;
        if (ownsOutputs) {
            status = "停车输出异常: " + failure.getMessage();
        }
    }

    String status() {
        return status;
    }
}
