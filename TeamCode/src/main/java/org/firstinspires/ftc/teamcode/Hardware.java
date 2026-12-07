package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.ArrayList;
import java.util.List;

/** 映射执行器。此阶段只获取句柄，不写执行器。 */
final class Hardware {
    final DcMotor frontLeft;
    final DcMotor frontRight;
    final DcMotor backLeft;
    final DcMotor backRight;
    final Servo turret;
    final Servo gate;
    final DcMotorEx flywheelPrimary;
    final DcMotorEx flywheelSecondary;
    final DcMotorSimple intake;

    private final List<String> errors = new ArrayList<>();

    Hardware(HardwareMap hardwareMap) {
        frontLeft = lookup(hardwareMap, DcMotor.class, Config.FRONT_LEFT_NAME);
        frontRight = lookup(hardwareMap, DcMotor.class, Config.FRONT_RIGHT_NAME);
        backLeft = lookup(hardwareMap, DcMotor.class, Config.BACK_LEFT_NAME);
        backRight = lookup(hardwareMap, DcMotor.class, Config.BACK_RIGHT_NAME);

        Servo turretServo = lookup(hardwareMap, Servo.class, Config.TURRET_NAME);
        Servo gateServo = lookup(hardwareMap, Servo.class, Config.GATE_NAME);
        if (turretServo != null && turretServo == gateServo) {
            errors.add("炮台和 Gate 指向同一舵机");
            turretServo = null;
            gateServo = null;
        }
        turret = turretServo;
        gate = gateServo;

        DcMotorEx primary = Config.FLYWHEEL_MOTOR_COUNT >= 1 && Config.FLYWHEEL_MOTOR_COUNT <= 2
                ? lookup(hardwareMap, DcMotorEx.class, Config.FLYWHEEL_PRIMARY_NAME) : null;
        DcMotorEx secondary = Config.FLYWHEEL_MOTOR_COUNT == 2
                ? lookup(hardwareMap, DcMotorEx.class, Config.FLYWHEEL_SECONDARY_NAME) : null;
        if (sharesDriveMotor(primary) || sharesDriveMotor(secondary) || (primary != null && primary == secondary)) {
            errors.add("飞轮电机与另一个飞轮或底盘电机使用了同一设备");
            primary = null;
            secondary = null;
        }
        flywheelPrimary = primary;
        flywheelSecondary = secondary;

        DcMotorSimple intakeDevice = lookup(hardwareMap, DcMotorSimple.class, Config.INTAKE_NAME);
        if (intakeDevice != null && (sharesDriveMotor(intakeDevice)
                || intakeDevice == primary || intakeDevice == secondary)) {
            errors.add("吸取与底盘或飞轮使用了同一设备");
            intakeDevice = null;
        }
        intake = intakeDevice;
    }

    private boolean sharesDriveMotor(DcMotorSimple motor) {
        return motor != null && (motor == frontLeft || motor == frontRight || motor == backLeft || motor == backRight);
    }

    String status() {
        return errors.isEmpty() ? "未发现已填写名称的映射错误" : String.join("、", errors);
    }

    private <T> T lookup(HardwareMap hardwareMap, Class<T> type, String name) {
        if (name == null || name.trim().isEmpty()) {
            return null;
        }
        try {
            return hardwareMap.get(type, name);
        } catch (RuntimeException exception) {
            errors.add(name + " (" + type.getSimpleName() + "): " + exception.getMessage());
            return null;
        }
    }
}
