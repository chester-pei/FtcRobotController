package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** 每轮发布经设备状态和数值校验的场地位姿。 */
public final class PinpointLocalization {
    private final Pose2D startPose;
    private final boolean initializeFieldPose;
    private GoBildaPinpointDriver driver;
    private Pose2D pose;
    private boolean startPoseApplied;
    private String status;

    public PinpointLocalization(
            HardwareMap hardwareMap,
            String name,
            double xPodOffsetMm,
            double yPodOffsetMm,
            double ticksPerMm,
            GoBildaPinpointDriver.EncoderDirection xDirection,
            GoBildaPinpointDriver.EncoderDirection yDirection,
            Pose2D startPose,
            boolean initializeFieldPose
    ) {
        this.startPose = startPose;
        this.initializeFieldPose = initializeFieldPose;
        if (name == null || name.trim().isEmpty()) {
            status = "请配置 Pinpoint 名称";
            return;
        }
        if (initializeFieldPose && (!Double.isFinite(xPodOffsetMm) || !Double.isFinite(yPodOffsetMm)
                || !Double.isFinite(ticksPerMm) || ticksPerMm <= 0
                || xDirection == null || yDirection == null)) {
            status = "请配置 Pinpoint 名称、测距轮偏移、分辨率和方向";
            return;
        }
        if (initializeFieldPose && !isValidPose(startPose)) {
            status = "请配置场地起始位姿";
            return;
        }

        try {
            GoBildaPinpointDriver device = hardwareMap.get(GoBildaPinpointDriver.class, name);
            if (!initializeFieldPose) {
                driver = device;
                status = "只读当前设备位姿，未设置场地起点";
                return;
            }
            // 偏移相对于车体跟踪点。X 轮偏移左正，Y 轮偏移前正。
            device.setOffsets(xPodOffsetMm, yPodOffsetMm, DistanceUnit.MM);
            device.setEncoderResolution(ticksPerMm, DistanceUnit.MM);
            device.setEncoderDirections(xDirection, yDirection);
            device.resetPosAndIMU();
            driver = device;
            status = "Pinpoint 正在校准，请保持车身静止";
        } catch (RuntimeException error) {
            status = "Pinpoint 初始化失败：" + error;
        }
    }

    public void update() {
        pose = null;
        if (driver == null) {
            return;
        }

        try {
            driver.update();
            GoBildaPinpointDriver.DeviceStatus deviceStatus = driver.getDeviceStatus();
            if (deviceStatus != GoBildaPinpointDriver.DeviceStatus.READY) {
                handleUnavailableStatus(deviceStatus);
                return;
            }
            // SDK 的可变批量读取路径不会把空的循环时间标记为读数故障。
            if (driver.getLoopTime() <= 0) {
                status = "Pinpoint 缺少有效的本轮读数";
                return;
            }
            if (initializeFieldPose && !startPoseApplied) {
                applyStartPose();
                return;
            }

            Pose2D current = driver.getPosition();
            if (isValidPose(current)) {
                pose = current;
                status = initializeFieldPose ? "READY" : "READY · 只读当前设备基准";
            } else {
                status = "Pinpoint 位姿数值无效";
            }
        } catch (RuntimeException error) {
            status = "Pinpoint 读取失败：" + error;
        }
    }

    void finishMatchInitialization() {
        // 比赛开始后允许驾驶，避免定位稍后恢复时把已移动的位置错当成起点。
        if (initializeFieldPose && driver != null && !startPoseApplied) {
            driver = null;
            pose = null;
            status = "开赛前未建立场地基准，请回起点重新初始化";
        }
    }

    public Pose2D pose() {
        return pose;
    }

    public String status() {
        return status;
    }

    private void applyStartPose() {
        try {
            driver.setPosition(startPose);
            startPoseApplied = true;
            // 等下轮读取设备返回的新位姿，再发布数据。
            status = "已写入起始位姿，等待新数据";
        } catch (RuntimeException error) {
            driver = null;
            status = "写入 Pinpoint 起始位姿失败，请重新初始化：" + error;
        }
    }

    private void handleUnavailableStatus(GoBildaPinpointDriver.DeviceStatus deviceStatus) {
        // 已经使用过起点后，重启或重新校准可能使设备丢失场地基准。
        // 需要从已知起点重新初始化，不能在行驶中自动覆写场地坐标。
        if (startPoseApplied && (deviceStatus == GoBildaPinpointDriver.DeviceStatus.NOT_READY
                || deviceStatus == GoBildaPinpointDriver.DeviceStatus.CALIBRATING)) {
            driver = null;
            status = "Pinpoint 丢失场地基准，请回起点重新初始化：" + deviceStatus;
        } else {
            status = "Pinpoint " + deviceStatus;
        }
    }

    private static boolean isValidPose(Pose2D value) {
        return value != null
                && Double.isFinite(value.getX(DistanceUnit.INCH))
                && Double.isFinite(value.getY(DistanceUnit.INCH))
                && Double.isFinite(value.getHeading(AngleUnit.RADIANS));
    }
}
