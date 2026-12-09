package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.concurrent.atomic.AtomicReference;

/** 每轮发布经设备状态和数值校验的场地位姿。 */
public final class PinpointLocalization {
    enum Startup { FIXED_START, READ_ONLY, AUTO_HANDOFF }

    private static final double START_POSITION_TOLERANCE_INCHES = 0.5;
    private static final double START_HEADING_TOLERANCE_DEGREES = 2;

    private static final class Handoff {
        final GoBildaPinpointDriver device;
        final Pose2D pose;
        final Config.Opening opening;
        final long recordedNanos;

        Handoff(GoBildaPinpointDriver device, Pose2D pose, Config.Opening opening, long recordedNanos) {
            this.device = device;
            this.pose = pose;
            this.opening = opening;
            this.recordedNanos = recordedNanos;
        }

        boolean isRecent() {
            return (System.nanoTime() - recordedNanos) / 1_000_000L < Config.AUTO_HANDOFF_MAX_AGE_MS;
        }

        boolean matches(Pose2D current) {
            return posesMatch(current, pose, Config.AUTO_HANDOFF_MAX_DISPLACEMENT_INCHES,
                    Config.AUTO_HANDOFF_MAX_HEADING_CHANGE_DEGREES);
        }
    }

    private static final AtomicReference<Handoff> AUTO_HANDOFF = new AtomicReference<>();

    private final Pose2D startPose;
    private final Startup startup;
    private Config.Opening opening;
    private Handoff pendingHandoff;
    private Long handoffStartedNanos;
    private GoBildaPinpointDriver driver;
    private Pose2D pose;
    private Pose2D lastConfirmedPose;
    private long lastConfirmedPoseNanos;
    private boolean startPoseWriteRequested;
    private boolean startPoseApplied;
    private String status;

    PinpointLocalization(HardwareMap hardwareMap, String name, double xPodOffsetMm, double yPodOffsetMm,
                         double ticksPerMm, GoBildaPinpointDriver.EncoderDirection xDirection,
                         GoBildaPinpointDriver.EncoderDirection yDirection, Config.Opening opening, Startup startup) {
        this.opening = opening;
        startPose = opening.startPose();
        this.startup = startup;
        if (startup == Startup.FIXED_START) {
            // 任何重新建立场地基准的入口都会使上一轮交接失效。
            AUTO_HANDOFF.set(null);
            if (!isValidPose(startPose) || !Double.isFinite(xPodOffsetMm) || !Double.isFinite(yPodOffsetMm)
                    || !Double.isFinite(ticksPerMm) || ticksPerMm <= 0
                    || xDirection == null || yDirection == null) {
                status = "请配置 Pinpoint 测距轮参数和场地起始位姿";
                return;
            }
        }
        if (name == null || name.trim().isEmpty()) {
            status = "请配置 Pinpoint 名称";
            return;
        }

        try {
            GoBildaPinpointDriver device = hardwareMap.get(GoBildaPinpointDriver.class, name);
            if (startup == Startup.READ_ONLY) {
                driver = device;
                status = "只读当前设备位姿，未设置场地起点";
                return;
            }
            if (startup == Startup.AUTO_HANDOFF) {
                Handoff available = AUTO_HANDOFF.get();
                if (available == null || available.device != device) {
                    status = "缺少同一 Pinpoint 的有效 AUTO 交接";
                    return;
                }
                pendingHandoff = available;
                this.opening = available.opening;
                driver = device;
                status = "校验 AUTO 结束位姿与当前读数";
                return;
            }
            // 偏移相对于车体跟踪点。X 轮偏移左正，Y 轮偏移前正。
            device.setOffsets(xPodOffsetMm, yPodOffsetMm, DistanceUnit.MM);
            device.setEncoderResolution(ticksPerMm, DistanceUnit.MM);
            device.setEncoderDirections(xDirection, yDirection);
            device.resetPosAndIMU();
            // 固件 3 起支持自定义批量读取。只读取本项目用到的状态、周期和位姿。
            if (device.getDeviceVersion() >= 3) {
                device.setBulkReadScope(
                        GoBildaPinpointDriver.Register.DEVICE_STATUS,
                        GoBildaPinpointDriver.Register.LOOP_TIME,
                        GoBildaPinpointDriver.Register.X_POSITION,
                        GoBildaPinpointDriver.Register.Y_POSITION,
                        GoBildaPinpointDriver.Register.H_ORIENTATION);
            }
            driver = device;
            status = "Pinpoint 正在校准，请保持车身静止";
        } catch (RuntimeException error) {
            status = "Pinpoint 初始化失败：" + error;
        }
    }

    public void update() {
        readPose();
        if (driver != null && handoffStartedNanos != null && !startPoseApplied) {
            updateHandoff();
        }
    }

    private void readPose() {
        pose = null;
        if (driver == null) {
            return;
        }

        boolean applyingStartPose = false;
        try {
            driver.update();
            GoBildaPinpointDriver.DeviceStatus deviceStatus = driver.getDeviceStatus();
            // I²C 空帧可能同时读出 NOT_READY 和 0 周期。CALIBRATING 是明确的设备状态。
            if ((deviceStatus == GoBildaPinpointDriver.DeviceStatus.READY
                    || deviceStatus == GoBildaPinpointDriver.DeviceStatus.NOT_READY) && driver.getLoopTime() <= 0) {
                status = "Pinpoint 缺少有效的本轮读数";
                return;
            }
            if (deviceStatus != GoBildaPinpointDriver.DeviceStatus.READY) {
                handleUnavailableStatus(deviceStatus);
                return;
            }
            if (startup == Startup.FIXED_START && !startPoseWriteRequested) {
                applyingStartPose = true;
                driver.setPosition(startPose);
                startPoseWriteRequested = true;
                status = "已下发起始位姿，等待读回确认";
                return;
            }

            Pose2D current = driver.getPosition();
            if (!isValidPose(current)) {
                status = "Pinpoint 位姿数值无效";
                return;
            }
            if (startup == Startup.FIXED_START && !startPoseApplied) {
                if (!posesMatch(current, startPose, START_POSITION_TOLERANCE_INCHES,
                        START_HEADING_TOLERANCE_DEGREES)) {
                    status = "Pinpoint 读回位姿与配置起点不符";
                    return;
                }
                startPoseApplied = true;
            }
            pose = current;
            switch (startup) {
                case AUTO_HANDOFF:
                    status = startPoseApplied ? "READY · 延续 AUTO 场地基准" : "等待 START 确认 AUTO 交接";
                    break;
                case READ_ONLY:
                    status = "READY · 只读当前设备基准";
                    break;
                case FIXED_START:
                    lastConfirmedPose = current;
                    lastConfirmedPoseNanos = System.nanoTime();
                    status = "READY";
                    break;
            }
        } catch (RuntimeException error) {
            if (applyingStartPose) {
                disable("写入 Pinpoint 起始位姿失败，请重新初始化：" + error);
            } else {
                status = "Pinpoint 读取失败：" + error;
            }
        }
    }

    void finishMatchInitialization() {
        // 比赛开始后允许驾驶，避免定位稍后恢复时把已移动的位置错当成起点。
        if (driver == null || startup == Startup.READ_ONLY) {
            return;
        }
        if (startup == Startup.AUTO_HANDOFF) {
            // INIT 的位姿用于预览。START 以后等待一帧可用于交接的位姿。
            handoffStartedNanos = System.nanoTime();
            update();
        } else if (!startPoseApplied) {
            disable("开赛前未确认场地起点，请回起点重新初始化 · " + status);
        }
    }

    private void updateHandoff() {
        if (!pendingHandoff.isRecent() || AUTO_HANDOFF.get() != pendingHandoff) {
            disable("AUTO 交接失败：结束记录已失效");
        } else if ((System.nanoTime() - handoffStartedNanos) / 1_000_000L >= Config.AUTO_HANDOFF_RETRY_MS) {
            disable("AUTO 交接失败：等待有效位姿超时 · " + status);
        } else if (pose == null) {
            status = "等待 AUTO 交接有效位姿 · " + status;
        } else if (!pendingHandoff.matches(pose) || !AUTO_HANDOFF.compareAndSet(pendingHandoff, null)) {
            disable("AUTO 交接失败：结束记录已失效或位姿偏差过大");
        } else {
            startPoseApplied = true;
            status = "READY · 延续 AUTO 场地基准";
        }
    }

    void recordAutoHandoff() {
        if (startup == Startup.FIXED_START && lastConfirmedPose != null) {
            // STOP 的读数无效时沿用最后一帧，交接期限仍从该帧的采样时间计算。
            Handoff handoff = new Handoff(driver, lastConfirmedPose, opening, lastConfirmedPoseNanos);
            AUTO_HANDOFF.set(handoff.isRecent() ? handoff : null);
        }
    }

    Config.Opening opening() {
        return opening;
    }

    private void disable(String reason) {
        driver = null;
        pose = null;
        lastConfirmedPose = null;
        status = reason;
    }

    public Pose2D pose() {
        return pose;
    }

    public String status() {
        return status;
    }

    private void handleUnavailableStatus(GoBildaPinpointDriver.DeviceStatus deviceStatus) {
        // 已经使用过起点后，重启或重新校准可能使设备丢失场地基准。
        // 需要从已知起点重新初始化，不能在行驶中自动覆写场地坐标。
        if ((startPoseApplied || startup == Startup.AUTO_HANDOFF)
                && (deviceStatus == GoBildaPinpointDriver.DeviceStatus.NOT_READY
                || deviceStatus == GoBildaPinpointDriver.DeviceStatus.CALIBRATING)) {
            disable("Pinpoint 丢失场地基准，请回起点重新初始化：" + deviceStatus);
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

    private static boolean posesMatch(Pose2D current, Pose2D reference, double positionTolerance,
                                      double headingTolerance) {
        double dx = current.getX(DistanceUnit.INCH) - reference.getX(DistanceUnit.INCH);
        double dy = current.getY(DistanceUnit.INCH) - reference.getY(DistanceUnit.INCH);
        double angle = AngleUnit.normalizeDegrees(
                current.getHeading(AngleUnit.DEGREES) - reference.getHeading(AngleUnit.DEGREES));
        return Math.hypot(dx, dy) <= positionTolerance && Math.abs(angle) <= headingTolerance;
    }
}
