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
    final Servo turretSecondary;
    final Servo gate;
    final Servo scoop;
    final DcMotorEx flywheelPrimary;
    final DcMotorEx flywheelSecondary;
    final DcMotorSimple intakePrimary;
    final DcMotorSimple intakeSecondary;

    private final List<String> errors = new ArrayList<>();

    Hardware(HardwareMap hardwareMap) {
        frontLeft = lookup(hardwareMap, DcMotor.class, Config.FRONT_LEFT_NAME);
        frontRight = lookup(hardwareMap, DcMotor.class, Config.FRONT_RIGHT_NAME);
        backLeft = lookup(hardwareMap, DcMotor.class, Config.BACK_LEFT_NAME);
        backRight = lookup(hardwareMap, DcMotor.class, Config.BACK_RIGHT_NAME);

        Servo turretServo = lookup(hardwareMap, Servo.class, Config.TURRET_NAME);
        Servo turretSecond = lookup(hardwareMap, Servo.class, Config.TURRET_SECONDARY_NAME);
        Servo gateServo = lookup(hardwareMap, Servo.class, Config.GATE_NAME);
        Servo scoopServo = lookup(hardwareMap, Servo.class, Config.SCOOP_NAME);
        boolean gateTurretConflict = sameServoPort(turretServo, gateServo) || sameServoPort(turretSecond, gateServo);
        boolean scoopTurretConflict = sameServoPort(turretServo, scoopServo) || sameServoPort(turretSecond, scoopServo);
        boolean scoopGateConflict = sameServoPort(gateServo, scoopServo);
        boolean turretConflict = sameServoPort(turretServo, turretSecond) || gateTurretConflict || scoopTurretConflict;
        if (turretConflict || scoopGateConflict) {
            errors.add("炮台两路、Gate 和 Scoop 必须使用各自的舵机端口");
        }
        turret = turretConflict ? null : turretServo;
        turretSecondary = turretConflict ? null : turretSecond;
        gate = gateTurretConflict || scoopGateConflict ? null : gateServo;
        scoop = scoopTurretConflict || scoopGateConflict ? null : scoopServo;

        DcMotorEx primary = Config.FLYWHEEL_MOTOR_COUNT >= 1 && Config.FLYWHEEL_MOTOR_COUNT <= 2
                ? lookup(hardwareMap, DcMotorEx.class, Config.FLYWHEEL_PRIMARY_NAME) : null;
        DcMotorEx secondary = Config.FLYWHEEL_MOTOR_COUNT == 2
                ? lookup(hardwareMap, DcMotorEx.class, Config.FLYWHEEL_SECONDARY_NAME) : null;
        boolean flywheelConflict = sharesDriveMotor(primary) || sharesDriveMotor(secondary)
                || sameMotorPort(primary, secondary);
        if (flywheelConflict) {
            errors.add("飞轮电机与另一个飞轮或底盘电机使用了同一设备");
        }
        flywheelPrimary = flywheelConflict ? null : primary;
        flywheelSecondary = flywheelConflict ? null : secondary;

        DcMotorSimple intake1 = lookup(hardwareMap, DcMotorSimple.class, Config.INTAKE_NAME);
        DcMotorSimple intake2 = lookup(hardwareMap, DcMotorSimple.class, Config.INTAKE_SECONDARY_NAME);
        if (sharesDriveOrFlywheelMotor(intake1, primary, secondary)
                || sharesDriveOrFlywheelMotor(intake2, primary, secondary)
                || (intake1 != null && intake1 == intake2)) {
            errors.add("两路吸取、底盘或飞轮重复使用同一电机");
            intake1 = null;
            intake2 = null;
        }
        intakePrimary = intake1;
        intakeSecondary = intake2;
    }

    private static boolean sameServoPort(Servo first, Servo second) {
        return first != null && second != null && (first == second
                || (first.getController() != null && first.getController() == second.getController()
                && first.getPortNumber() == second.getPortNumber()));
    }

    private static boolean sameMotorPort(DcMotor first, DcMotor second) {
        return first != null && second != null && (first == second
                || (first.getController() != null && first.getController() == second.getController()
                && first.getPortNumber() == second.getPortNumber()));
    }

    private boolean sharesDriveOrFlywheelMotor(DcMotorSimple motor, DcMotor flywheel1, DcMotor flywheel2) {
        return motor != null && (sharesDriveMotor(motor) || motor == flywheel1 || motor == flywheel2);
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
