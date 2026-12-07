package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** 在源码中填写新车实测值。空字符串、null 和 NaN 表示尚未配置。 */
public final class Config {
    public enum TuningTest { NONE, PINPOINT, TURRET_CENTER, TURRET_MIN, TURRET_MAX, GATE_BLOCK }

    // 【待确认】在驾驶站运行 Robot Tuning 时，只测试此项。
    public static final TuningTest TUNING_TEST = TuningTest.NONE;

    // 【待确认】按新车 Driver Station 配置填写四轮名称和方向。
    static final String FRONT_LEFT_NAME = "";
    static final String FRONT_RIGHT_NAME = "";
    static final String BACK_LEFT_NAME = "";
    static final String BACK_RIGHT_NAME = "";
    static final DcMotorSimple.Direction FRONT_LEFT_DIRECTION = null;
    static final DcMotorSimple.Direction FRONT_RIGHT_DIRECTION = null;
    static final DcMotorSimple.Direction BACK_LEFT_DIRECTION = null;
    static final DcMotorSimple.Direction BACK_RIGHT_DIRECTION = null;
    static final double DRIVE_MAX_POWER = 0.5;

    // 【待确认】Pinpoint 编码器名称、偏移（毫米）、分辨率（每毫米计数）和方向。
    static final String PINPOINT_NAME = "";
    static final double X_POD_OFFSET_MM = Double.NaN;
    static final double Y_POD_OFFSET_MM = Double.NaN;
    static final double POD_TICKS_PER_MM = Double.NaN;
    static final GoBildaPinpointDriver.EncoderDirection X_POD_DIRECTION = null;
    static final GoBildaPinpointDriver.EncoderDirection Y_POD_DIRECTION = null;

    // 【待确认】起点和目标共用场地坐标系。距离用英寸，逆时针为正角。
    static final double START_X_INCHES = Double.NaN;
    static final double START_Y_INCHES = Double.NaN;
    static final double START_HEADING_DEGREES = Double.NaN;
    static final double TARGET_X_INCHES = Double.NaN;
    static final double TARGET_Y_INCHES = Double.NaN;

    // 【待校准】炮台转轴相对 Pinpoint 所跟踪的车体参考点的前、左偏移。
    static final double TURRET_FORWARD_INCHES = Double.NaN;
    static final double TURRET_LEFT_INCHES = Double.NaN;

    // 【待确认】实物处于位置模式，且名称与硬件配置一致。
    static final String TURRET_NAME = "";
    // 【待校准】车头为 0°；右端为负角，左端为正角。指令位置可正向或反向递增。
    static final double TURRET_RIGHT_DEGREES = Double.NaN;
    static final double TURRET_LEFT_DEGREES = Double.NaN;
    static final double TURRET_RIGHT_POSITION = Double.NaN;
    static final double TURRET_CENTER_POSITION = Double.NaN;
    static final double TURRET_LEFT_POSITION = Double.NaN;
    // 【待校准】每秒允许的归一化舵机指令变化量。
    static final double TURRET_POSITION_PER_SECOND = Double.NaN;

    // 【待确认】Gate 舵机在 Driver Station 中的名称。
    static final String GATE_NAME = "";
    // 【待校准】挡球位。GATE_BLOCK 测试和 TeleOp 共用此值。
    static final double GATE_BLOCK_POSITION = Double.NaN;

    private Config() {
    }

    static Pose2D startPose() {
        if (!Double.isFinite(START_X_INCHES) || !Double.isFinite(START_Y_INCHES)
                || !Double.isFinite(START_HEADING_DEGREES)) {
            return null;
        }
        return new Pose2D(DistanceUnit.INCH, START_X_INCHES, START_Y_INCHES,
                AngleUnit.DEGREES, START_HEADING_DEGREES);
    }

    static boolean isServoPosition(double value) {
        return Double.isFinite(value) && value >= 0 && value <= 1;
    }
}
