package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** 用同一场地坐标系里的车身位姿和目标点计算炮台角及水平距离。 */
public final class Aim {
    /** Robot 每轮覆写同一个结果，发射状态机只在本轮读取。 */
    static final class Target {
        double degrees = Double.NaN;
        double distanceInches = Double.NaN;
        double rpmDistanceInches = Double.NaN;

        void invalidate() {
            degrees = Double.NaN;
            distanceInches = Double.NaN;
            rpmDistanceInches = Double.NaN;
        }
    }

    private Aim() {
    }

    /**
     * 偏移从 Pinpoint 跟踪点量到炮台轴心，单位为英寸，沿车体向前和向左为正。
     * 将相对车头的角度和距离写入本轮结果。角度逆时针为正，无效目标写入 NaN。
     */
    static void solve(
            Target result,
            Pose2D pose,
            double targetXInches,
            double targetYInches,
            double turretForwardInches,
            double turretLeftInches,
            double leadXInches,
            double leadYInches
    ) {
        if (pose == null) {
            result.invalidate();
            return;
        }

        double heading = pose.getHeading(AngleUnit.RADIANS);
        double fieldDeltaX = targetXInches - pose.getX(DistanceUnit.INCH);
        double fieldDeltaY = targetYInches - pose.getY(DistanceUnit.INCH);
        double cosHeading = Math.cos(heading);
        double sinHeading = Math.sin(heading);

        // 将目标向量转入车体坐标，再减去炮台轴心偏移。
        double forward = cosHeading * fieldDeltaX + sinHeading * fieldDeltaY - turretForwardInches;
        double left = -sinHeading * fieldDeltaX + cosHeading * fieldDeltaY - turretLeftInches;
        double distanceInches = Math.hypot(forward, left);
        if (!Double.isFinite(distanceInches) || distanceInches < 1e-9) {
            result.invalidate();
            return;
        }

        // 从瞄准向量中减去车的位移与球继承的平移速度造成的偏移。
        double aimForward = forward - (cosHeading * leadXInches + sinHeading * leadYInches);
        double aimLeft = left - (-sinHeading * leadXInches + cosHeading * leadYInches);
        double rpmDistanceInches = leadXInches == 0 && leadYInches == 0
                ? distanceInches : Math.hypot(aimForward, aimLeft);
        if (!Double.isFinite(rpmDistanceInches) || rpmDistanceInches < 1e-9) {
            result.invalidate();
            return;
        }
        double angle = Math.toDegrees(Math.atan2(aimLeft, aimForward));
        result.degrees = angle >= 180 ? angle - 360 : angle;
        result.distanceInches = distanceInches;
        result.rpmDistanceInches = rpmDistanceInches;
    }
}
