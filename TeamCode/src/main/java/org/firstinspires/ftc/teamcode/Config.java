package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * 新车设备映射和标定值。编辑本文件后重新编译部署。
 * 空字符串、null 和 NaN 表示待填写或采用该项注明的默认行为。
 * 先在 Robot Tuning 验证单个机构，再启用完整发射。
 */
public final class Config {
    public enum TuningTest {
        NONE, PINPOINT, TURRET_CENTER, TURRET_MIN, TURRET_MAX, GATE_BLOCK, GATE_OPEN, FLYWHEEL, FLYWHEEL_PIDF
    }

    // Robot Tuning 在按 START 后运行此项。NONE 表示只看遥测。
    public static final TuningTest TUNING_TEST = TuningTest.NONE;

    // 【待确认】四轮名称须与当前启用的机器人硬件配置一致，按车头视角区分前后左右。
    static final String FRONT_LEFT_NAME = "";
    static final String FRONT_RIGHT_NAME = "";
    static final String BACK_LEFT_NAME = "";
    static final String BACK_RIGHT_NAME = "";
    // 【待确认】逐轮填写 FORWARD 或 REVERSE，使各轮正功率对应车身向前的轮向。
    static final DcMotorSimple.Direction FRONT_LEFT_DIRECTION = null;
    static final DcMotorSimple.Direction FRONT_RIGHT_DIRECTION = null;
    static final DcMotorSimple.Direction BACK_LEFT_DIRECTION = null;
    static final DcMotorSimple.Direction BACK_RIGHT_DIRECTION = null;
    // 底盘功率上限，范围 (0, 1]，当前初值为 0.5。
    static final double DRIVE_MAX_POWER = 0.5;

    // 【待确认】机器人硬件配置中 Pinpoint 设备的名称。
    static final String PINPOINT_NAME = "";
    // 【待校准】测距轮相对定位参考点的偏移，单位 mm。X 轮向左为正，Y 轮向前为正。
    static final double X_POD_OFFSET_MM = Double.NaN;
    static final double Y_POD_OFFSET_MM = Double.NaN;
    // 【待校准】测距轮每移动 1 mm 的编码器计数，两个轮共用。
    static final double POD_TICKS_PER_MM = Double.NaN;
    // 【待确认】向车身前方移动时 X 测距轮计数为正，向车身左侧移动时 Y 测距轮计数为正。
    static final GoBildaPinpointDriver.EncoderDirection X_POD_DIRECTION = null;
    static final GoBildaPinpointDriver.EncoderDirection Y_POD_DIRECTION = null;

    // 【待确认】INIT 时使用的固定起点，实际摆车位置和车头朝向要与这里一致。
    // X、Y 用英寸，航向用度。场地 X 正向为 0°，逆时针为正。
    static final double START_X_INCHES = Double.NaN;
    static final double START_Y_INCHES = Double.NaN;
    static final double START_HEADING_DEGREES = Double.NaN;
    // 【待确认】当前程序使用的一组固定瞄准点，与起点共用场地原点和轴方向，单位为英寸。
    static final double TARGET_X_INCHES = Double.NaN;
    static final double TARGET_Y_INCHES = Double.NaN;

    // 【待校准】从 Pinpoint 所跟踪的车体参考点量到炮台转轴，单位为英寸。向前、向左为正。
    static final double TURRET_FORWARD_INCHES = Double.NaN;
    static final double TURRET_LEFT_INCHES = Double.NaN;

    // 【待确认】使用位置模式舵机。名称须与机器人硬件配置一致。
    static final String TURRET_NAME = "";
    // 【待校准】机械安全端点相对车头的实测角度，单位为度。车头为 0°，右负左正。
    static final double TURRET_RIGHT_DEGREES = Double.NaN;
    static final double TURRET_LEFT_DEGREES = Double.NaN;
    // 【待校准】右端、正前方、左端对应的舵机指令值，范围 [0, 1]。正前方值须在两端值之间。
    static final double TURRET_RIGHT_POSITION = Double.NaN;
    static final double TURRET_CENTER_POSITION = Double.NaN;
    static final double TURRET_LEFT_POSITION = Double.NaN;
    // 【待校准】归一化舵机指令每秒最多变化多少，范围 (0, 1]。这是指令变化率。
    static final double TURRET_POSITION_PER_SECOND = Double.NaN;

    // 【待确认】机器人硬件配置中 Gate 位置舵机的名称。
    static final String GATE_NAME = "";
    // 【待校准】挡球位的舵机指令，范围 [0, 1]。收球和预热时使用此值，可用 GATE_BLOCK 核对。
    static final double GATE_BLOCK_POSITION = Double.NaN;
    // 【待校准】放球位的舵机指令，范围 [0, 1]，须与挡球位不同。可用 GATE_OPEN 核对。
    static final double GATE_OPEN_POSITION = Double.NaN;

    // 【待确认】两台吸取马达在机器人硬件配置中的名称。分别设置方向，使正功率都把球送向 Gate。
    static final String INTAKE_NAME = "";
    static final String INTAKE_SECONDARY_NAME = "";
    static final DcMotorSimple.Direction INTAKE_DIRECTION = null;
    static final DcMotorSimple.Direction INTAKE_SECONDARY_DIRECTION = null;
    // 【待校准】左肩键普通收球时两台马达共用的正转功率，范围 (0, 1]。
    static final double INTAKE_POWER = Double.NaN;
    // 【待校准】短反转功率填正数 (0, 1]，程序会取负号。时长单位为 ms，0 表示关闭短反转。
    static final double INTAKE_REVERSE_POWER = Double.NaN;
    static final long INTAKE_REVERSE_MS = 0;

    // 【待确认】吸取、Gate 和飞轮单项验证后再设为 true，启用 A 键的发射流程。
    static final boolean SHOOTING_ENABLED = false;
    // 【待校准】发送放球位置给 Gate 舵机后，等待机构实际到位再送料。填入实测耗时，单位 ms。
    static final long GATE_OPEN_DELAY_MS = 0;
    // 【待校准】从送料电机正转开始计时，单位 ms。计满后先停送料，再关 Gate。
    static final long SHOT_FEED_MS = 0;
    // 【待校准】从下发挡球指令到 Gate 实物关好的等待时间，单位 ms。开赛后和放球后都要等完才收球。
    // 开门等待、送料时长和关门等待都须填正值。0 表示尚未标定。
    static final long GATE_CLOSE_DELAY_MS = 0;
    // 【待校准】发射时两台吸取马达共用的正转送料功率，范围 (0, 1]。NaN 沿用 INTAKE_POWER。
    static final double SHOT_FEED_POWER = Double.NaN;
    // 【待校准】停吸取或完成短反转后等待飞轮到速的上限，填正值，单位 ms。超时后 Gate 保持关闭。
    static final long SHOT_READY_TIMEOUT_MS = 0;

    // 本车使用两台带编码器的飞轮电机。两台的名称、方向和每圈计数都要填写。
    // 调试时可用 0 禁用，或用 1 只启用 PRIMARY。
    static final int FLYWHEEL_MOTOR_COUNT = 2;
    static final String FLYWHEEL_PRIMARY_NAME = "";
    static final String FLYWHEEL_SECONDARY_NAME = "";
    // 【待确认】分别填写 FORWARD 或 REVERSE，使命令的正转方向把球送出。
    static final DcMotorSimple.Direction FLYWHEEL_PRIMARY_DIRECTION = null;
    static final DcMotorSimple.Direction FLYWHEEL_SECONDARY_DIRECTION = null;

    // 【待校准】每个飞轮实际转一圈时，对应编码器增加的计数。有齿轮或皮带传动时计入传动比。
    static final double FLYWHEEL_PRIMARY_TICKS_PER_REV = Double.NaN;
    static final double FLYWHEEL_SECONDARY_TICKS_PER_REV = Double.NaN;

    // 【待校准】TeleOp 第一次按 A 后的固定预热转速，单位 RPM。NaN 时跟随当前计划的发射转速。
    static final double FLYWHEEL_PREHEAT_RPM = Double.NaN;
    // 【待校准】距离表留空时使用的固定发射转速，单位 RPM。
    static final double FLYWHEEL_MATCH_RPM = Double.NaN;
    // 【待校准】每行填写 {炮台轴心到瞄准点的水平距离（英寸）, 实测所需转速（RPM）}。
    // 至少填写两行，距离从近到远严格递增。区间内插值，超出范围时使用最近的端点转速。
    static final double[][] FLYWHEEL_RPM_BY_DISTANCE_INCHES = {};
    // 【待校准】FLYWHEEL 和 FLYWHEEL_PIDF 共用的测试转速，按实车可承受的低转速填写。
    static final double FLYWHEEL_TEST_RPM = Double.NaN;
    // 【待校准】机构允许的最高转速。预热、发射和测试转速都受此值限制。
    static final double FLYWHEEL_MAX_RPM = Double.NaN;
    // 【待校准】实测值可偏离目标多少 RPM，以及要持续多少 ms 才算到速。启用发射时两项都须为正。
    // 两台飞轮启用时，两路都进容差才开始计算持续时间。
    static final double FLYWHEEL_READY_TOLERANCE_RPM = Double.NaN;
    static final int FLYWHEEL_READY_DWELL_MS = 200;

    // 【待校准】把 null 改成 new PIDFCoefficients(p, i, d, f)，按 P、I、D、F 顺序填实测参数。
    // 调 PID 时把 F 填 0。FLYWHEEL_PIDF 使用这些系数，FLYWHEEL 使用控制器原有系数。
    static final PIDFCoefficients FLYWHEEL_PRIMARY_PIDF = null;
    // 【待校准】第二个飞轮可单独设置。留 null 时沿用 PRIMARY，单飞轮忽略此项。
    static final PIDFCoefficients FLYWHEEL_SECONDARY_PIDF = null;
    // 【待确认】调试验证后，可设为 true 让比赛预热和发射使用上面这组系数。
    static final boolean FLYWHEEL_USE_TUNED_PIDF_IN_MATCH = false;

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
