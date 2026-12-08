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
        NONE, PINPOINT, TURRET_PRIMARY_CENTER, TURRET_SECONDARY_CENTER,
        TURRET_CENTER, TURRET_MIN, TURRET_MAX, GATE_BLOCK, GATE_OPEN,
        SCOOP_RETRACT, SCOOP_DEPLOY, FLYWHEEL, FLYWHEEL_PIDF
    }

    public enum TargetSwitchAxis { X, Y }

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
    // 【待确认】固定瞄准点，也是开启半场切换后的低坐标侧目标。与起点共用场地坐标，单位 in。
    static final double TARGET_X_INCHES = Double.NaN;
    static final double TARGET_Y_INCHES = Double.NaN;
    // 选场地 X 或 Y 判断跨线。null 使用固定点。分界与滞回宽度均为 in，0 滞回表示直接跨线切换。
    static final TargetSwitchAxis TARGET_SWITCH_AXIS = null;
    static final double TARGET_SWITCH_BOUNDARY_INCHES = Double.NaN;
    static final double TARGET_SWITCH_HYSTERESIS_INCHES = 0;
    static final double TARGET_HIGH_X_INCHES = Double.NaN;
    static final double TARGET_HIGH_Y_INCHES = Double.NaN;

    // AUTO 和单独练习的固定起点都使用上面 START。每个路点是 {场地 X in, 场地 Y in, 航向度}。
    // 【待确认】按实际路线依次填写，空表时 AUTO 原地等待。
    static final double[][] AUTO_WAYPOINTS = {};
    // 以下是低速路点控制的初始调试值，底盘仍受 DRIVE_MAX_POWER 限制。
    static final double AUTO_MAX_COMMAND = 0.5;
    static final double AUTO_TRANSLATION_GAIN = 0.05;
    static final double AUTO_TURN_GAIN = 0.01;
    static final double AUTO_POSITION_TOLERANCE_INCHES = 2;
    static final double AUTO_HEADING_TOLERANCE_DEGREES = 5;
    // AUTO 结束后允许继承 Pinpoint 基准的窗口与位姿变化范围。
    static final long AUTO_HANDOFF_MAX_AGE_MS = 30_000;
    static final double AUTO_HANDOFF_MAX_DISPLACEMENT_INCHES = 6;
    static final double AUTO_HANDOFF_MAX_HEADING_CHANGE_DEGREES = 15;

    // 【待校准】从 Pinpoint 所跟踪的车体参考点量到炮台转轴，单位为英寸。向前、向左为正。
    static final double TURRET_FORWARD_INCHES = Double.NaN;
    static final double TURRET_LEFT_INCHES = Double.NaN;

    // 【待确认】两只位置舵机驱动同一根炮台轴，名称须对应不同舵机端口。
    static final String TURRET_NAME = "";
    static final String TURRET_SECONDARY_NAME = "";
    // 【待校准】1:2 齿轮传动后的炮台轴实测角度。车头为 0°，右负左正。
    static final double TURRET_RIGHT_DEGREES = Double.NaN;
    static final double TURRET_LEFT_DEGREES = Double.NaN;
    // 【待校准】主、辅助舵机各自的右端、正前方、左端指令，范围 [0, 1]。
    // 右和左指炮台轴方向；镜像安装可使两只舵机的指令增减方向相反。
    static final double TURRET_RIGHT_POSITION = Double.NaN;
    static final double TURRET_CENTER_POSITION = Double.NaN;
    static final double TURRET_LEFT_POSITION = Double.NaN;
    static final double TURRET_SECONDARY_RIGHT_POSITION = Double.NaN;
    static final double TURRET_SECONDARY_CENTER_POSITION = Double.NaN;
    static final double TURRET_SECONDARY_LEFT_POSITION = Double.NaN;
    // 【待校准】共用角度指令变化上限，单位为炮台轴的度/秒。
    static final double TURRET_DEGREES_PER_SECOND = Double.NaN;
    // 【待校准】开局首次命令正前方后，机构从最远可用角度回正并稳定的实测时间，单位 ms。
    static final long TURRET_STARTUP_SETTLE_MS = 0;
    // 【待校准】正常追踪的到位估计，使用轴角指令容差与实测机构稳定时间。
    static final double TURRET_READY_TOLERANCE_DEGREES = Double.NaN;
    static final long TURRET_READY_DWELL_MS = 0;

    // 【待确认】机器人硬件配置中 Gate 位置舵机的名称。
    static final String GATE_NAME = "";
    // 【待校准】挡球位的舵机指令，范围 [0, 1]。收球和预热时使用此值，可用 GATE_BLOCK 核对。
    static final double GATE_BLOCK_POSITION = Double.NaN;
    // 【待校准】放球位的舵机指令，范围 [0, 1]，须与挡球位不同。可用 GATE_OPEN 核对。
    static final double GATE_OPEN_POSITION = Double.NaN;

    // 【待校准】Scoop 独立位置舵机。X 键切换收回/取球，延时仅用于估计到位。
    static final String SCOOP_NAME = "";
    static final double SCOOP_RETRACTED_POSITION = Double.NaN;
    static final double SCOOP_DEPLOYED_POSITION = Double.NaN;
    static final long SCOOP_RETRACT_MS = 0;
    static final long SCOOP_DEPLOY_MS = 0;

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
    // 【待校准】停吸取或完成短反转后等待炮台和飞轮就绪的上限，填正值，单位 ms。
    static final long SHOT_READY_TIMEOUT_MS = 0;
    // 【待校准】飞轮固定/动态转速都使用实测有效射距，单位是炮台轴到目标的水平距离（英寸）。
    static final double SHOT_MIN_DISTANCE_INCHES = Double.NaN;
    static final double SHOT_MAX_DISTANCE_INCHES = Double.NaN;

    // 本车是单飞轮、两台马达共轴。两台都填名称和方向，编码器只读 PRIMARY。
    // 调试时可用 0 禁用，或用 1 只启用 PRIMARY。
    static final int FLYWHEEL_MOTOR_COUNT = 2;
    static final String FLYWHEEL_PRIMARY_NAME = "";
    static final String FLYWHEEL_SECONDARY_NAME = "";
    // 【待确认】分别填写 FORWARD 或 REVERSE，让正功率驱动两台马达朝相同的轴向转动。
    static final DcMotorSimple.Direction FLYWHEEL_PRIMARY_DIRECTION = null;
    static final DcMotorSimple.Direction FLYWHEEL_SECONDARY_DIRECTION = null;

    // 【待校准】实车直流马达为 goBILDA 5000-0002-0001。转动飞轮轴一圈，读取主马达编码器增加的计数。
    // 按飞轮到马达的实际传动计数，炮台舵机的 1:2 齿轮比独立标定。
    static final double FLYWHEEL_PRIMARY_TICKS_PER_REV = Double.NaN;

    // 【待校准】TeleOp 第一次按 A 后的固定预热转速，单位 RPM。NaN 时跟随当前计划的发射转速。
    static final double FLYWHEEL_PREHEAT_RPM = Double.NaN;
    // 【待校准】距离表留空时使用的固定发射转速，单位 RPM。
    static final double FLYWHEEL_MATCH_RPM = Double.NaN;
    // 【待校准】每行填写 {炮台轴心到瞄准点的水平距离（英寸）, 实测所需转速（RPM）}。
    // 至少填写两行，距离从近到远严格递增。区间内插值，超出范围时使用最近的端点转速。
    static final double[][] FLYWHEEL_RPM_BY_DISTANCE_INCHES = {};
    // 【待校准】FLYWHEEL 固定功率测试。填 (0, 1] 内的低功率，查看飞轮轴的实际 RPM。
    static final double FLYWHEEL_TEST_POWER = Double.NaN;
    // 【待校准】FLYWHEEL_PIDF 闭环测试使用的目标轴速，单位 RPM。
    static final double FLYWHEEL_TEST_RPM = Double.NaN;
    // 【待校准】飞轮轴最高转速。限制闭环目标，固定功率测试实测达到此值时停止。
    static final double FLYWHEEL_MAX_RPM = Double.NaN;
    // 【待校准】实测值可偏离目标多少 RPM，以及要持续多少 ms 才算到速。启用发射时两项都须为正。
    // 轴速进入容差后开始计时，离开容差后重新计时。
    static final double FLYWHEEL_READY_TOLERANCE_RPM = Double.NaN;
    static final int FLYWHEEL_READY_DWELL_MS = 200;

    // 【待校准】共轴软件环使用一组 new PIDFCoefficients(p, i, d, f)，调试和比赛共用。
    // 输入用轴速 RPM，时间用秒，输出为两台马达共用的 0 到 1 功率。
    // P、F 单位是功率/RPM，I 是功率/(RPM·秒)，D 是功率·秒/RPM。调 PID 时令 F 为 0。
    static final PIDFCoefficients FLYWHEEL_PIDF = null;

    private Config() {
    }

    static Pose2D startPose() {
        return new Pose2D(DistanceUnit.INCH, START_X_INCHES, START_Y_INCHES,
                AngleUnit.DEGREES, START_HEADING_DEGREES);
    }

    static boolean isServoPosition(double value) {
        return value >= 0 && value <= 1;
    }
}
